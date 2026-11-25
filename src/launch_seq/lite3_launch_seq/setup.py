from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'lite3_launch_seq'

# Exported model directories present at build time (listed in tools/models.yaml).
model_dirs = [
    (os.path.join('share', package_name, d), glob(os.path.join(d, '*')))
    for d in sorted(glob('models/*')) if os.path.isdir(d)
]

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ] + model_dirs,
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='WS',
    maintainer_email='huiws2001@gmail.com',
    description='Launch alignment on the target balloon.',
    license='TODO',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'align_node = lite3_launch_seq.align_node:main',
        ],
    },
)
