from glob import glob
from setuptools import setup

package_name = 'rover_autonomy'

setup(
    name=package_name,
    version='0.4.0',
    packages=[package_name, package_name + '.examples'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='THI Rover',
    maintainer_email='todo@example.com',
    description='Autonomy framework for the lunar rover: interface, ROS 2 runtime, editable implementation and examples.',
    license='MIT',
    entry_points={
        'console_scripts': [
            'autonomy_runtime = rover_autonomy.autonomy_runtime:main',
        ],
    },
)
