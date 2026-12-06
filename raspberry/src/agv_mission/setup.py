from glob import glob

from setuptools import find_packages, setup

package_name = 'agv_mission'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='riccardosch',
    maintainer_email='riccardoschiavo003@gmail.com',
    description='Mission of the AGV: runs the skills in order and remembers the progress.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={'console_scripts': ['mission = agv_mission.mission_node:main']},
)
