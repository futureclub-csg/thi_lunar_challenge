from glob import glob
from setuptools import setup

package_name = 'rover_mission'

setup(
    name=package_name,
    version='0.4.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/missions', glob('missions/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='THI Rover',
    maintainer_email='todo@example.com',
    description='Training missions for the lunar rover: definitions, beacon, arrival indication and evaluation.',
    license='MIT',
    entry_points={'console_scripts': ['mission_node = rover_mission.mission_node:main']},
)
