from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'drone_vision'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools', 'depthai'],
    zip_safe=True,
    maintainer='px4-wizard',
    maintainer_email='px4-wizard@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'camera_node = drone_vision.camera_node:main',
            'mavlink_listener = drone_vision.mavlink_listener:main',
            'drone_control = drone_vision.drone_control:main',
        ],
    },
)