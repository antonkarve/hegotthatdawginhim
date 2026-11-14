from glob import glob

from setuptools import find_packages, setup

package_name = 'lite3_tof'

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
    description='VL53L7CX ToF driver node.',
    license='TODO',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'tof_node = lite3_tof.nodes.tof_node:main',
        ],
    },
)
