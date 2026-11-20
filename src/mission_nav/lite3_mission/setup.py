from glob import glob

from setuptools import find_packages, setup

package_name = 'lite3_mission'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config',
            glob('config/*.yaml') + glob('config/*.xml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Luke',
    maintainer_email='lukekhor314@gmail.com',
    description='Mission control, exploration and stairs registry.',
    license='TODO',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'mission_control_node = '
            'lite3_mission.nodes.mission_control_node:main',
            'exploration_node = lite3_mission.nodes.exploration_node:main',
            'odom_bridge_node = lite3_mission.nodes.odom_bridge_node:main',
            'arena_frame_node = lite3_mission.nodes.arena_frame_node:main',
            'stairs_registry_node = '
            'lite3_mission.nodes.stairs_registry_node:main',
        ],
    },
)
