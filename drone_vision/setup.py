from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'drone_vision'

setup(
    name=package_name,
    version='0.2.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'requirements.txt']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Ajaya Dahal',
    maintainer_email='ajayadahal1000@gmail.com',
    description='OAK-D person following for PX4 over MAVLink',
    license='TODO: choose a license',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'camera_node = drone_vision.camera_node:main',
            'mavlink_listener = drone_vision.mavlink_listener:main',
            'drone_control = drone_vision.drone_control:main',
            'sim_person_node = drone_vision.sim_person_node:main',
            'fake_px4 = drone_vision.fake_px4:main',
            'preflight_check = drone_vision.preflight:main',
            'flight_recorder = drone_vision.flight_recorder:main',
        ],
    },
)
