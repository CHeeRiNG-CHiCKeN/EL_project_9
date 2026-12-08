"""Keep the supplied PF interface; avoid likelihood underflow and angle wrap bugs."""
import numpy as np
import rclpy
from particle_filter.particle_filter import ParticleFiler
from pf_log_model import beam_weights, circular_pose
from scipy.ndimage import distance_transform_edt, gaussian_filter, map_coordinates


def match_walls(pose, rays, field, origin, res):
    """Bounded robust point-to-map refinement, with a PF prior in weak axes."""
    delta = np.zeros(3)
    for _ in range(3):
        x,y,a = pose+delta
        c,s = np.cos(a),np.sin(a)
        dx,dy = rays @ [c,-s], rays @ [s,c]
        coords = [(y+dy-origin[1])/res-.5,(x+dx-origin[0])/res-.5]
        e,gy,gx = [map_coordinates(f,coords,order=1,cval=1.) for f in field]
        # Ignore outliers, especially returns from objects absent on the map.
        wt = np.maximum(0.,1.-(e/.28)**2)**2
        if np.sum(wt)<20:
            return np.zeros(3)
        j = np.column_stack([gx,gy,dx*gy-dy*gx])
        reg = np.diag([3.,3.,20.])
        delta -= np.linalg.solve(j.T@(wt[:,None]*j)+reg,j.T@(wt*e)+reg@delta)
        delta = np.clip(delta,[-.16,-.16,-.06],[.16,.16,.06])
    return delta


class StableParticleFilter(ParticleFiler):
    def sensor_model(self, proposal_dist, obs, weights):
        angles = np.ascontiguousarray(self.downsampled_angles,dtype=np.float32)
        queries = np.ascontiguousarray(proposal_dist,dtype=np.float32)
        ranges = np.empty(len(queries)*len(angles),dtype=np.float32)
        self.range_method.calc_range_repeat_angles(queries,angles,ranges)
        weights[:] = beam_weights(obs,ranges.reshape(len(queries),len(angles)),
                                  self.sensor_model_table,self.map_info.resolution,
                                  1.0/self.INV_SQUASH_FACTOR,skip_dynamic=True)

    def motion_model(self, proposal_dist, action):
        action = np.array(action,copy=True)
        action[2] = np.arctan2(np.sin(action[2]),np.cos(action[2]))
        # Motion odometry is measured at the base, particles at the scanner.
        action[0] += .27*(np.cos(action[2])-1.)
        action[1] += .27*np.sin(action[2])
        super().motion_model(proposal_dist,action)
        proposal_dist[:,2] = np.arctan2(np.sin(proposal_dist[:,2]),np.cos(proposal_dist[:,2]))

    def expected_pose(self):
        # Parent update converts this laser-frame result to the base once.
        pose = circular_pose(self.particles,self.weights)
        info = self.map_info
        if abs(info.origin.orientation.z)>1e-6:
            return pose
        res = info.resolution
        if not hasattr(self,'wall_field'):
            free = self.permissible_region
            signed = distance_transform_edt(free)-distance_transform_edt(~free)
            dist = gaussian_filter(res*(signed-.5*np.sign(signed)),1.)
            self.wall_field = (dist,*np.gradient(dist,res))
        angles = self.downsampled_angles
        ranges = self.downsampled_ranges
        keep = (ranges>.15)&(ranges<self.MAX_RANGE_METERS-.05)
        rays = np.column_stack([ranges*np.cos(angles),ranges*np.sin(angles)])[keep]
        shift = match_walls(pose,rays,self.wall_field,
                            [info.origin.position.x,info.origin.position.y],res)
        self.particles += shift
        return pose+shift


def main():
    rclpy.init()
    node = StableParticleFilter()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__=='__main__':main()
