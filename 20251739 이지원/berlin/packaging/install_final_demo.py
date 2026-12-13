"""Install a whitelist of autonomy files; protect supplied simulation/scoring."""
import hashlib
import json
from pathlib import Path
import shutil
import subprocess


STACK = Path('/home/misys/forza_ws/race_stack')
DEST = Path('/home/misys/final_eval')


def protected_hashes():
    roots = [STACK/'base_system/f110_simulator/f1tenth_gym',
             STACK/'base_system/f110_simulator/f1tenth_gym_ros',
             STACK/'install/f1tenth_gym_ros', STACK/'install/race_manager']
    roots += [p for p in STACK.rglob('race_manager') if p.is_dir() and '/build/' not in str(p)]
    result = {}
    for root in roots:
        for path in root.rglob('*'):
            if not path.is_file() or any(x in path.parts for x in ('.git','__pycache__')):
                continue
            if path.suffix in ('.pyc','.nbc','.nbi'):
                continue
            result[str(path.relative_to(STACK))] = hashlib.sha256(path.read_bytes()).hexdigest()
    if not result:
        raise RuntimeError('Protected packages not found in supplied image')
    return result


def apply_official(bundle):
    expected=json.loads((bundle/'official_source_sha256.json').read_text())
    applied={}
    for name,digest in expected.items():
        relative=Path(name)
        if relative.is_absolute() or '..' in relative.parts:
            raise RuntimeError('Invalid official path')
        source=bundle/'official'/relative
        if hashlib.sha256(source.read_bytes()).hexdigest()!=digest:
            raise RuntimeError('Official file differs: '+name)
        targets=[STACK/relative]
        if source.name=='sim.yaml':
            targets.append(STACK/'install/stack_master/share/stack_master/config/SIM/sim.yaml')
        elif source.suffix=='.yaml':
            targets.append(STACK/'install/race_manager/share/race_manager/config'/source.name)
        else:
            targets.append(STACK/'install/race_manager/lib/python3.10/site-packages/race_manager'/source.name)
        for target in targets:
            target.parent.mkdir(parents=True,exist_ok=True)
            shutil.copyfile(source,target)
            applied[str(target)]=hashlib.sha256(target.read_bytes()).hexdigest()
    reviewed=json.loads((DEST/'official_setting_sha256.json').read_text())
    if applied!=reviewed:
        raise RuntimeError('Installed official targets differ from the reviewed ten-file manifest')
    return applied


def main():
    bundle = Path(__file__).resolve().parent/'payload'
    runtime = bundle/'runtime'
    if not runtime.is_dir():
        raise RuntimeError('payload/runtime is required alongside installer')
    before = protected_hashes()
    DEST.mkdir(parents=True,exist_ok=True)
    # These generic module names would shadow the installed ROS packages.
    # Only remove legacy files owned by this installer, never ROS packages.
    for name in ('state_machine.py','spline_planner.py'):
        legacy = DEST/name
        if legacy.is_file():
            legacy.unlink()
    for path in runtime.iterdir():
        if path.is_file():
            shutil.copy2(path, DEST/path.name)
    # One allowed package implementation, with preserved input speed messages.
    for relative in ['utilities/nodes/speed_scaler/speed_scaler/speed_scaler.py',
                     'install/speed_scaler/lib/python3.10/site-packages/speed_scaler/speed_scaler.py']:
        target = STACK/relative
        target.parent.mkdir(parents=True,exist_ok=True)
        shutil.copy2(DEST/'speed_scaler.py',target)
    # PF map selection is an allowed localization change, not simulator code.
    for relative in ['particle_filter/launch/localize_launch.py',
                     'install/particle_filter/share/particle_filter/launch/localize_launch.py']:
        target = STACK/relative
        target.parent.mkdir(parents=True,exist_ok=True)
        shutil.copy2(bundle/'localize_launch.py',target)
    map_source = bundle/'berlin'
    map_target = STACK/'stack_master/maps/berlin'
    if map_source.is_dir():
        shutil.copytree(map_source,map_target,dirs_exist_ok=True)
    after = protected_hashes()
    if before != after:
        raise RuntimeError('Protected simulator/race-manager files changed during installation')
    # Only the instructor's verified release may update protected files.
    apply_official(bundle)
    after = protected_hashes()
    command = ('source /opt/ros/humble/setup.bash; '
               'source /home/misys/forza_ws/race_stack/install/setup.bash; '
               'cd /home/misys/final_eval; '
               'python3 -c "import static_corridor_state, spline_side_fallback, '
               'evaluation_pp, sensor_state, sensor_twist, stable_particle_filter, measured_tracking; print(\'AUTONOMY_IMPORTS_OK\')"')
    subprocess.run(['bash','-lc',command],check=True)
    (DEST/'protected_packages.json').write_text(json.dumps(after,indent=2))
    manifest = {p.name:hashlib.sha256(p.read_bytes()).hexdigest()
                for p in DEST.iterdir() if p.is_file() and p.suffix in ('.py','.json','.yaml','.sh')
                and p.name not in ('frozen_manifest.json','protected_packages.json')}
    (DEST/'frozen_manifest.json').write_text(json.dumps(manifest,indent=2))
    shutil.copy2(bundle.parent/'README.md','/home/misys/README.md')
    print('Installed fixed PF/IMU + Spliner + PP evaluation pipeline.')
    print('Autonomy stage preserved protected packages; verified official release refreshed baseline:',len(after),'files')


if __name__ == '__main__':
    main()
