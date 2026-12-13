"""CPU residual MPPI about a feedback tracking policy."""

from math import atan, cos, sin, sqrt, tan

from numba import njit
import numpy as np


@njit(cache=True)
def rollout_bicycle(pose, speed, steer, nominal, speed_limit, path, arc,
                    residual, dt, wheelbase, rear_axle, lateral_limit, stopping_factor):
    count, horizon, _ = residual.shape
    positions = np.empty((horizon, count, 2))
    directions = np.empty_like(positions)
    cost = np.zeros(count)
    first_command = np.empty((count, 2))
    path_x = np.ascontiguousarray(path[:, 0])
    path_y = np.ascontiguousarray(path[:, 1])
    for sample in range(count):
        x, y, yaw = pose
        velocity, angle, previous_angle = speed, steer, steer
        reference = 0.
        for i in range(horizon):
            nearest = 0
            best = np.inf
            for k in range(len(arc)):
                distance = (x - path_x[k])**2 + (y - path_y[k])**2
                if distance < best:
                    nearest = k
                    best = distance
            reference = arc[nearest]
            lookahead = min(arc[-1], reference + 0.55 + 0.16 * velocity)
            fx, fy = cos(yaw), sin(yaw)
            # Use the same segment and weight for both coordinates.
            j = nearest
            while j < len(arc) - 2 and arc[j + 1] <= lookahead:
                j += 1
            k = min(j + 1, len(arc) - 1)
            alpha = (lookahead - arc[j]) / max(arc[k] - arc[j], 1e-9)
            tx = path_x[j] + alpha * (path_x[k] - path_x[j]) - x + rear_axle * fx
            ty = path_y[j] + alpha * (path_y[k] - path_y[j]) - y + rear_axle * fy
            prior = atan(wheelbase * 2. * (fx * ty - fy * tx) / max(tx * tx + ty * ty, 0.04))
            if i == 0:
                prior = nominal
            steer_residual, speed_residual = residual[sample, i]
            target_angle = min(0.418, max(-0.418, prior + steer_residual))
            remaining = max(0., arc[-1] - reference - 0.4)
            lateral_speed = sqrt(lateral_limit * wheelbase / max(abs(tan(target_angle)), 0.012))
            bound = min(speed_limit, sqrt(stopping_factor * remaining), lateral_speed)
            target_speed = max(0., bound + speed_residual)
            if i == 0:
                first_command[sample, 0] = target_speed
                first_command[sample, 1] = target_angle

            angle += min(3.2 * dt, max(-3.2 * dt, target_angle - angle))
            gain = 4.7 if target_speed > velocity else 12.
            velocity += min(7., max(-7.5, gain * (target_speed - velocity))) * dt
            slip = atan(rear_axle / wheelbase * tan(angle))
            rate = velocity * cos(slip) * tan(angle) / wheelbase
            course = yaw + slip + 0.5 * dt * rate
            x += dt * velocity * cos(course)
            y += dt * velocity * sin(course)
            yaw += dt * rate

            # Lateral error is independent of along-path lattice quantization.
            k = min(nearest, len(arc) - 2)
            tangent_x = (path_x[k + 1] - path_x[k]) / max(arc[k + 1] - arc[k], 1e-6)
            tangent_y = (path_y[k + 1] - path_y[k]) / max(arc[k + 1] - arc[k], 1e-6)
            lateral = (y - path_y[nearest]) * tangent_x - (x - path_x[nearest]) * tangent_y
            alignment = cos(course) * tangent_x + sin(course) * tangent_y
            excess = max(0., abs(velocity * rate) - lateral_limit)
            cost[sample] += (0.75 * excess**2 + 4.0 * lateral**2 + 0.18 * (1. - alignment)
                             + 7.0 * steer_residual**2 + 0.13 * speed_residual**2
                             + 1.5 * (target_angle - previous_angle)**2)
            previous_angle = target_angle
            positions[i, sample, 0], positions[i, sample, 1] = x, y
            directions[i, sample, 0], directions[i, sample, 1] = cos(yaw), sin(yaw)
        cost[sample] -= 0.50 * reference
    return positions, directions, cost, first_command


class ResidualMPPI:
    """Optimize steering and speed corrections around the current tracking policy."""

    dt = 0.05
    horizon = 15
    pairs = 18
    temperature = 0.75
    safety_margin = 0.05

    def __init__(self, track_map, wheelbase, rear_axle, width, length, laser_offset, *, sprint=False):
        self.stopping_factor = 12.0 if sprint else 6.8
        self.map = track_map
        self.wheelbase = wheelbase
        self.rear_axle = rear_axle
        self.radius = width / 2 + 0.055
        # Include the forward range guard used by the deployed laser geometry.
        front = max(length / 2, laser_offset + wheelbase / 2) + 0.035
        self.body = np.linspace(-length / 2 + width / 2, front - self.radius, 5)
        self.sequence = np.zeros((self.horizon, 2))
        self.previous_stamp = None
        self.rng = np.random.default_rng(104)
        self.sigma = np.array([0.047, 0.47])
        self.lower = np.array([-0.11, -2.5])
        self.upper = np.array([0.11, 0.0])
        self.clearance = np.inf
        self.stopped_since = None

    def warmup(self):
        # Compile the live array signature before the first scan. Do not
        # consume controller samples or advance the warm start.
        arc = np.arange(4, dtype=float)
        rollout_bicycle(np.zeros(3), 0., 0., 0., 1., np.column_stack((arc, arc * 0.)),
                        arc, self.sequence[None], self.dt, self.wheelbase, self.rear_axle, 4.8, self.stopping_factor)

    def reset(self):
        self.sequence.fill(0.)
        self.previous_stamp = None
        self.stopped_since = None

    def footprint_margin(self, positions, directions, obstacles):
        if hasattr(self.map, 'body_clearance'):
            clearance, _ = self.map.body_clearance(positions, directions, self.body, obstacles)
            return clearance - self.radius
        footprint = positions[..., None, :] + directions[..., None, :] * self.body[:, None]
        margin = self.map.distance(footprint).min(axis=-1) - self.radius
        if obstacles is not None:
            distance = obstacles.query(footprint)[0].min(axis=-1) - self.radius
            margin = np.minimum(margin, distance)
        return margin

    def evaluate(self, pose, speed, steer, nominal, limit, path, arc, obstacles, residual, lateral_limit):
        positions, directions, cost, command = rollout_bicycle(
            pose, speed, steer, nominal, limit, path, arc, residual,
            self.dt, self.wheelbase, self.rear_axle, lateral_limit, self.stopping_factor)
        margin = self.footprint_margin(positions, directions, obstacles)
        risk = np.maximum(0., 0.16 - margin)
        cost += 22. * np.sum(risk**2, axis=0) + 5. * np.max(risk, axis=0)
        return cost, margin.min(axis=0), command, margin[-1]

    def escape_arc(self, pose, speed, steer, nominal, limit, obstacles, current):
        """Check sustained steering over twice the normal time horizon."""
        target = np.linspace(-0.418, 0.418, 15)
        angle = np.full_like(target, steer)
        velocity = speed
        yaw = np.full_like(target, pose[2])
        xy = np.tile(pose[:2], (len(target), 1)).astype(float)
        positions = np.empty((2 * self.horizon, len(target), 2))
        directions = np.empty_like(positions)
        for i in range(len(positions)):
            angle += np.clip(target - angle, -3.2 * self.dt, 3.2 * self.dt)
            velocity += (4.7 if limit > velocity else 12.) * (limit - velocity) * self.dt
            slip = np.arctan(self.rear_axle / self.wheelbase * np.tan(angle))
            delta = velocity * np.cos(slip) * np.tan(angle) * self.dt / self.wheelbase
            course = yaw + slip + 0.5 * delta
            xy += velocity * self.dt * np.column_stack((np.cos(course), np.sin(course)))
            yaw += delta
            positions[i] = xy
            directions[i] = np.column_stack((np.cos(yaw), np.sin(yaw)))
        margin = self.footprint_margin(positions, directions, obstacles)
        gaps = margin.min(axis=0)
        valid = (gaps >= max(0.025, current - 0.04)) & (margin[-1] >= current + 0.018)
        if not np.any(valid):
            return None
        score = gaps - 0.08 * np.abs(target - nominal)
        index = np.argmax(np.where(valid, score, -np.inf))
        self.clearance = gaps[index]
        return limit, target[index]

    def command(self, pose, speed, steer, nominal, limit, path, arc, obstacles, stamp, lateral_limit):
        if self.previous_stamp is not None:
            shift = np.clip((stamp - self.previous_stamp) / self.dt, 0., self.horizon)
            grid = np.arange(self.horizon)
            self.sequence = np.column_stack([
                np.interp(grid + shift, grid, sequence, right=0.)
                for sequence in self.sequence.T
            ]) * 0.82
        self.previous_stamp = stamp

        noise = self.rng.normal(size=(self.pairs, self.horizon, 2))
        for i in range(1, self.horizon):
            noise[:, i] = 0.68 * noise[:, i - 1] + 0.733 * noise[:, i]
        noise *= self.sigma
        samples = np.clip(self.sequence + np.concatenate((noise, -noise)), self.lower, self.upper)
        samples = np.concatenate((samples, self.sequence[None], np.zeros((1, self.horizon, 2))))
        # At low speed the time horizon may end before the bend apex.
        # Preview the path heading beyond the normal tracking target.
        if speed < 2.5 and arc[-1] >= 1.6:
            chord = np.array([np.interp(1.6, arc, axis) - np.interp(1.2, arc, axis)
                              for axis in path.T])
            angle = np.arctan2(chord[1], chord[0]) - pose[2]
            turn = np.arctan2(np.sin(angle), np.cos(angle))
            if abs(turn) > 1.50 and nominal * turn < 0.:
                # The near target may briefly point back towards the entry
                # lane after passing an obstacle. Avoid unwinding the turn
                # when the exit heading still differs by nearly 90 degrees.
                minimum = min(0.418, 0.22 + 0.48 * (abs(turn) - 1.50))
                nominal = np.sign(turn) * max(minimum, nominal * np.sign(turn))
            elif abs(turn) > 1.05 and nominal * turn >= 0.:
                # Start winding on steering sooner for hairpins. Waiting
                # for the near target alone can leave no forward exit.
                bias = 0.20 + np.clip((abs(turn) - 1.35) * 0.25, 0., 0.16)
                nominal = np.clip(nominal + bias * np.sign(turn), -0.418, 0.418)
        cost, margins, commands, _ = self.evaluate(
            pose, speed, steer, nominal, limit, path, arc, obstacles, samples, lateral_limit)

        safe = margins >= self.safety_margin
        if not np.any(safe):
            if speed < 0.12 and self.stopped_since is None:
                self.stopped_since = stamp
            if speed < 0.65 and self.stopped_since is not None:
                if stamp - self.stopped_since > 0.25:
                    current = self.footprint_margin(pose[:2], np.array([
                        np.cos(pose[2]), np.sin(pose[2])]), obstacles)
                    creep = samples.copy()
                    creep[:, :, 1] = 0.
                    costs, gaps, controls, terminal = self.evaluate(
                        pose, speed, steer, nominal, min(limit, 0.55), path, arc,
                        obstacles, creep, lateral_limit)
                    # Inside the extra buffer, allow forward escape only when
                    # the swept footprint stays clear and the exit gains room.
                    escapes = ((gaps >= max(0.016, current - 0.008))
                               & (terminal >= current + 0.018))
                    if np.any(escapes):
                        index = np.argmin(np.where(escapes, costs, np.inf))
                        self.sequence.fill(0.)
                        self.clearance = gaps[index]
                        return controls[index]
                    escape = self.escape_arc(pose, speed, steer, nominal, min(limit, 0.55),
                                             obstacles, current)
                    if escape is not None:
                        self.sequence.fill(0.)
                        return escape
            elif speed > 0.65:
                self.stopped_since = None
            # If no normal predicted sequence is feasible, stop while steering
            # toward the least obstructed feasible braking rollout.
            braking = samples.copy()
            braking[:, :, 1] = -limit
            costs, gaps, controls, _ = self.evaluate(
                pose, speed, steer, nominal, limit, path, arc, obstacles, braking, lateral_limit)
            index = np.argmin(costs + 90. * np.maximum(0., -gaps))
            self.sequence.fill(0.)
            self.clearance = gaps[index]
            return controls[index]

        self.stopped_since = None

        # Importance correction for sampling around a nonzero warm start.
        # Use innovations of the correlated noise, matching the AR(1) sampler.
        perturbation = (samples - self.sequence) / self.sigma
        center = self.sequence / self.sigma
        innovations = perturbation.copy()
        innovations[:, 1:] = (perturbation[:, 1:] - 0.68 * perturbation[:, :-1]) / 0.733
        center = np.vstack((center[0], (center[1:] - 0.68 * center[:-1]) / 0.733))
        cost += self.temperature * np.sum(center * innovations, axis=(1, 2))
        log_weight = -(cost[safe] - cost[safe].min()) / self.temperature
        weights = np.exp(log_weight)
        weights /= weights.sum()
        sequence = np.sum(samples[safe] * weights[:, None, None], axis=0)
        _, margin, command, _ = self.evaluate(
            pose, speed, steer, nominal, limit, path, arc, obstacles, sequence[None], lateral_limit)
        if margin[0] < self.safety_margin:
            index = np.argmin(np.where(safe, cost, np.inf))
            self.sequence = samples[index]
            self.clearance = margins[index]
            return commands[index]
        self.sequence = sequence
        self.clearance = margin[0]
        return command[0]
