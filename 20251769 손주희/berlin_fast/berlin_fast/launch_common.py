"""Paths and simulator settings shared by sim.launch.py and racer.launch.py."""

from pathlib import Path

from ament_index_python.packages import get_package_prefix, get_package_share_directory
import yaml


def settings(map_name):
    workspace = Path(get_package_prefix('stack_master')).parents[1]
    directory = workspace / 'stack_master' / 'maps' / map_name
    sim = Path(get_package_share_directory('stack_master')) / 'config' / 'SIM'
    return dict(
        directory=directory,
        map_file=directory / f'{map_name}.yaml',
        sim_dir=sim,
        bridge=yaml.safe_load((sim / 'sim.yaml').read_text())['bridge']['ros__parameters'],
        vehicle=yaml.safe_load((sim / 'sim_params.yaml').read_text()),
    )
