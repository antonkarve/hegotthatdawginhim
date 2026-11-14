from glob import glob

from setuptools import find_packages, setup

package_name = 'lite3_locomotion'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Luke',
    maintainer_email='lukekhor314@gmail.com',
    description='Locomotion manager and stairs and curtain behaviours.',
    license='TODO',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'locomotion_manager_node = '
            'lite3_locomotion.nodes.locomotion_manager_node:main',
            'stairs_behaviour_node = '
            'lite3_locomotion.nodes.stairs_behaviour_node:main',
            'curtain_behaviour_node = '
            'lite3_locomotion.nodes.curtain_behaviour_node:main',
        ],
    },
)
