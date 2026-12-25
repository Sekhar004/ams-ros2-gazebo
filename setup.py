from glob import glob
from setuptools import find_packages, setup

package_name = 'ams_simbot'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/config', glob('config/*')),
        ('share/' + package_name + '/worlds', glob('worlds/*')),
        ('share/' + package_name + '/models/waffle_pi', glob('models/waffle_pi/*')),
        ('share/' + package_name + '/maps', glob('maps/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='AMS Project Group',
    maintainer_email='student@example.com',
    description='Autonomous mapping and navigation of TurtleBot3 Waffle Pi in Gazebo Harmonic',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'reactive_explorer = ams_simbot.reactive_explorer:main',
            'frontier_explorer = ams_simbot.frontier_explorer:main',
            'waypoint_mission = ams_simbot.waypoint_mission:main',
            'vision_detector = ams_simbot.vision_detector:main',
        ],
    },
)
