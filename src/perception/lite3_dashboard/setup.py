from glob import glob

from setuptools import find_packages, setup

package_name = 'lite3_dashboard'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config',
            glob('config/*.yaml') + glob('config/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Anton',
    maintainer_email='antonkarve@gmail.com',
    description='Operator dashboard for the Lite 3 run (laptop only).',
    license='TODO',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'dashboard = lite3_dashboard.app:main',
        ],
    },
)
