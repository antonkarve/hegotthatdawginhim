from setuptools import find_packages, setup

package_name = 'lite3_mission_nav_common'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Luke',
    maintainer_email='lukekhor314@gmail.com',
    description='Helpers shared by the mission_nav Python packages.',
    license='TODO',
    tests_require=['pytest'],
)
