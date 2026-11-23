from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'lite3_perception'

# Exported model directories present at build time (committed; listed in
# tools/models.yaml). Rebuild after adding a model.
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
        ('share/' + package_name + '/config/calibration',
            glob('config/calibration/*.yaml')),
    ] + model_dirs,
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Anton',
    maintainer_email='antonkarve@gmail.com',
    description='Perception nodes for the Lite 3 search-and-rescue challenge.',
    license='TODO',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'detector_node = lite3_perception.nodes.detector_node:main',
            'lidar_fusion_node = lite3_perception.nodes.lidar_fusion_node:main',
            'qr_reader_node = lite3_perception.nodes.qr_reader_node:main',
            'scene_query_node = lite3_perception.nodes.scene_query_node:main',
            'reporter_node = lite3_perception.nodes.reporter_node:main',
            'scoring_client_node = '
            'lite3_perception.nodes.scoring_client_node:main',
            'static_frames_node = '
            'lite3_perception.nodes.static_frames_node:main',
            'side_camera_supervisor_node = '
            'lite3_perception.nodes.side_camera_supervisor_node:main',
            'image_relay_node = lite3_perception.nodes.image_relay_node:main',
        ],
    },
)
