import glob

from setuptools import find_packages, setup

package_name = 'drone_control'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob.glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools', 'opencv-python', 'numpy', 'pymavlink'],
    zip_safe=True,
    maintainer='mvk',
    maintainer_email='mvk@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'drone_controller = drone_control.drone_controller:main',
            'grid_mission = drone_control.grid_mission:main',
            'vision_detector = drone_control.vision_detector:main',
            'health_mapper = drone_control.health_mapper:main',
            'mission_replanner = drone_control.mission_replanner:main',
            'obstacle_bridge = drone_control.obstacle_bridge:main',
            'mission_guard = drone_control.mission_guard:main',
        ],
    },
)
