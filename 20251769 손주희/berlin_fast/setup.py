from setuptools import setup

setup(
    name='berlin_fast',
    version='0.1.0',
    packages=['berlin_fast'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/berlin_fast']),
        ('share/berlin_fast', ['package.xml']),
        ('share/berlin_fast/launch', ['launch/sim.launch.py', 'launch/racer.launch.py']),
        ('share/berlin_fast/config', ['config/berlin.rviz']),
    ],
    entry_points={'console_scripts': ['racer = berlin_fast.racer:main']},
)
