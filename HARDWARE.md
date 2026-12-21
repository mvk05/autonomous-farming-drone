# Hardware

The actual flight hardware this repo targets, as confirmed directly by the
project owner (several of this repo's own config comments previously
guessed wrong specifics -- e.g. "Pixhawk 6C Mini" and a MAPIR Survey3
multispectral camera -- those have been corrected to match this file).

## Flight controller

**Pixhawk 2.4.8**, running an older PX4 firmware build.

Pixhawk 2.4.8 is an older FMUv2-class board with limited flash. Recent PX4
releases dropped official support for FMUv2 boards, so confirm which PX4
version is actually flashed, and that any newer PX4 feature this repo's
code/config touches is actually present in that build, before assuming
compatibility:
- `OBSTACLE_DISTANCE` mavlink message handling (obstacle_bridge.py / Collision
  Prevention) -- this message has existed in PX4 for a long time, likely fine.
- The `MissionItem`/`MissionPlan` fields grid_mission.py and mission_replanner.py
  use via MAVSDK.
- `config/collision_prevention.params`' `CP_*` parameters.

## Obstacle avoidance: two lidars (front + rear)

Two 2D lidars, front- and rear-facing. See obstacle_bridge.py's module
docstring for why rear matters at all on a forward-facing-camera survey
drone: grid_mission.py's boustrophedon pattern alternates which way the
vehicle actually travels along each line without re-yawing, so the vehicle's
trailing end is sometimes the end about to back into something.

No specific lidar model was confirmed, so the code assumes the generic,
extremely common convention: each lidar publishes a `sensor_msgs/LaserScan`
(front on `/scan_front`, rear on `/scan_rear`). If the actual lidars'
drivers publish something else (a different topic name, or a 3D
lidar/depth camera's `PointCloud2` instead of a 2D `LaserScan`), the
subscriptions in obstacle_bridge.py and mission_guard.py need to be swapped
for that driver's real output.

The 180-degree rear mount offset (`REAR_LIDAR_MOUNT_YAW_OFFSET_DEG` in
obstacle_bridge.py) assumes the rear lidar is mounted facing directly
opposite the front one -- confirm/correct this against the actual physical
mounting once hardware is in hand.

## Camera

A **Waveshare/Arducam IMX219 CSI camera module** (e.g.
[IMX219-160](https://www.amazon.com/dp/B07T43K7LC), 8MP, 160° FOV), connected
via CSI ribbon cable to the companion computer's camera connector (Jetson-
class Argus CSI stack) -- confirmed to match `vision_detector.py`'s existing
`build_camera_pipeline()` GStreamer pipeline (`nvarguscamerasrc`), which was
already written for exactly this kind of module.

This is an **ordinary visible-light RGB sensor, not a multispectral
(red+NIR) camera**, and it is **not** PWM-triggered off a Pixhawk AUX pin.
Two things in this repo were originally built around a different camera (a
MAPIR Survey3 RGN, PWM-triggered via PX4's `camera_trigger` driver) and don't
apply to this hardware:

- `config/camera_trigger.params` and the PX4 mission-item camera-trigger
  commands that used to be in `grid_mission.py` -- **removed**. Capture
  instead happens independently and continuously on the companion computer,
  via `vision_detector.py`'s own GStreamer capture loop, regardless of what
  the current mission is doing.
- `drone_control/ndvi_pipeline.py` and `process_ndvi_survey.py` -- **kept,
  but dormant**: the NDVI algorithm itself is genuinely camera-agnostic and
  still tested, but it needs a real NIR-band image, which this camera can't
  produce. Nothing currently feeds it live frames. `vision_detector.py`'s
  classical HSV / YOLOv8-scaffold crop-stress detector is what's actually
  live on this hardware, and only needs ordinary RGB frames.

## Companion computer

Not explicitly named in the repo, but implied by the stack: needs to run
ROS 2 (CI targets Humble) plus Python with MAVSDK, pymavlink, and OpenCV --
something in the Raspberry Pi 4/5 or Jetson class, not a microcontroller
(the IMX219's CSI/Argus capture pipeline in particular assumes a Jetson-
class board specifically).
