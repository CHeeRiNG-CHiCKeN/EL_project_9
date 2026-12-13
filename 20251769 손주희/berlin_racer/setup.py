from setuptools import setup

setup(
    name='berlin_racer',
    version='0.1.0',
    packages=['berlin_racer'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/berlin_racer']),
        ('share/berlin_racer', ['package.xml']),
        ('share/berlin_racer/launch', ['launch/berlin.launch.py']),
        ('share/berlin_racer/config', ['config/berlin.rviz']),
    ],
    entry_points={'console_scripts': ['racer = berlin_racer.racer:main']},
)
