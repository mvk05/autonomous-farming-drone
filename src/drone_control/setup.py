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
    install_requires=[
        'setuptools', 'opencv-python', 'numpy', 'pymavlink',
        # Pinned <4: this code uses the old gRPC-based MAVSDK-Python API
        # (mavsdk.System, mavsdk.mission.MissionItem, mavsdk.telemetry.FixType).
        # Since v4, 'mavsdk' on PyPI is a different native binding with no
        # such submodules -- an unpinned install breaks every MAVSDK-touching
        # file in this package. mavsdk<4 is a frozen snapshot (no further
        # updates); the actively maintained continuation of this same API is
        # the separately-named 'mavsdk-grpc' package, worth migrating to.
        'mavsdk<4',
    ],
    zip_safe=True,
    maintainer='mvk',
    maintainer_email='mvk@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
        # Optional: only needed if STRESS_MODEL_WEIGHTS_PATH is configured
        # to point at trained YOLOv8 weights (vision_detector.py) -- no such
        # weights ship with this codebase yet. Not in install_requires since
        # it's a heavy dependency unused by every deployment today, which
        # still runs the classical HSV detector.
        'yolo': [
            'ultralytics',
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
            'battery_guard = drone_control.battery_guard:main',
        ],
    },
)
