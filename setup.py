import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'greenswip_robotics'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'media'), ['module_b_perception/sample_path.mp4']),
],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='harman',
    maintainer_email='harmanpareek22334@gmail.com',
    description='ROS 2 Localization, Perception-to-Control, and Nav2 Autonomy Pipeline',
    license='MIT',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'mock_sensors = module_a_localization.mock_sensors:main',
            'vision_control = module_b_perception.vision_control_starter:main',
            'mock_nav2_server = module_c_navigation.mock_nav2_server:main',
            'nav2_commander_task = module_c_navigation.nav2_commander_task:main',
        ],
    },
)