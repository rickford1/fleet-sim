# Real robot: design brief

The starting point for designing the physical robot. Everything under *Fixed by the
sim* is what the software is already tuned for: match it, or change the sim to match
the robot, so Nav2, the EKF and the tag localizer carry over. Everything under *Still
to decide* is open.

Sources: `fleet_robot_description/urdf/fleet_robot.xacro` (geometry),
`fleet_navigation/config/nav2_params.yaml` (speeds, footprint),
`fleet_localization/config/ekf.yaml` (sensor fusion), `sites/room/tags.yaml` (tags).

## Fixed by the sim

### Layout

Origin is the robot's turning centre: the midpoint between the two drive wheels, at
axle height. +x is forward.

| Part | Size | Position |
|---|---|---|
| Chassis | 400 × 300 × 150 mm (L × W × H) | centre 50 mm ahead of the axle; bottom 20 mm above the wheel tops |
| Drive wheels (2) | 100 mm diameter, 40 mm wide | axle 50 mm behind the chassis centre; 350 mm apart, centre to centre |
| Caster (1) | 50 mm ball | 150 mm ahead of the chassis centre, on the centreline |
| Lidar | 80 mm diameter, 40 mm tall (sim stand-in for an RPLidar A1) | on top, centred on the chassis; scan plane about 290 mm off the floor |
| Camera (camera robots) | Pi Camera Module class | front edge, centred, lens about 285 mm off the floor, looking straight ahead, level |
| IMU | small board | at the chassis centre, flat |

Total mass in sim: about 6 kg.

- **Footprint:** Nav2 treats the robot as a circle of radius 250 mm (`robot_radius`)
  around the turning centre. The sim chassis doesn't quite fit: it sits 50 mm ahead of
  the axle, so its front corners are 290 mm out. Inflation hides that in sim. For the
  real robot, either centre the chassis over the axle (then 400 × 300 just fits) or
  set `robot_radius` to the real farthest point plus a margin.
- **Lidar:** needs a clear 360° view at its height. Anything taller than the lidar
  base, like a mast, blocks part of the scan; if something has to be there, keep it
  thin and tell the software to ignore those angles. The A1's minimum range is 150 mm.
- **Robots seeing each other:** they don't need to. The coordinator shares every
  robot's position with the others' costmaps.
- **Camera and tags:** home tags are mounted with their centre at camera height
  (280 mm in sim). If the camera height changes, move the tags to match. Field of
  view in sim: 62° horizontal, 640 × 480. A robot at home sits about 0.7 m from its tag.

### Speed and acceleration

| | Value |
|---|---|
| Top speed | 0.26 m/s forward; no reversing under Nav2 |
| Top turn rate | 1.0 rad/s |
| Acceleration limits | 2.5 m/s², 3.2 rad/s² (set high in sim; real motors will be the limit) |

Derived motor requirements, with 100 mm wheels:
- **Wheel speed:** 0.26 m/s is about 50 rpm at the wheel. Pick motors around
  100–150 rpm (at the gearbox output) for headroom.
- **Torque:** 6 kg accelerating at a realistic 0.5 m/s² needs about 0.08 N·m per
  wheel. Aim for 0.2–0.3 N·m (2–3 kg·cm) per motor for margin on rough floors and
  thresholds.
- **Encoders:** required. Odometry comes from wheel speed. Aim for at least 1000
  counts per wheel revolution (quadrature, after the gearbox): about 0.3 mm per count.

### Software interface

The real robot has to publish and accept the same topics the sim does. Everything
above this layer (EKF, AMCL, Nav2, dispatcher, tag localizer) then runs unchanged.
Each robot runs in its own namespace (`/robot1/...`).

| Topic | Type | Direction | From |
|---|---|---|---|
| `cmd_vel` | `geometry_msgs/Twist` | in | Nav2: forward speed + turn rate to drive |
| `wheel/odom` | `nav_msgs/Odometry` | out | wheel encoders: forward speed and turn rate (the EKF only uses those two) |
| `imu` | `sensor_msgs/Imu` | out | IMU: orientation and angular velocity, about 100 Hz |
| `scan` | `sensor_msgs/LaserScan` | out | lidar (`rplidar_ros` driver) |
| `camera/image_raw`, `camera/camera_info` | `sensor_msgs/Image`, `CameraInfo` | out | camera (needs a calibration for `camera_info`) |

The robot's frames match the URDF: `base_link` at the turning centre, `lidar_link`,
`imu_link`, `camera_link`.

**IMU heading:** the EKF fuses the IMU's absolute yaw as well as its yaw rate. In sim
that heading is perfect. A cheap IMU's absolute yaw depends on its magnetometer,
which indoors near motors is unreliable. Either pick an IMU with good onboard fusion
and test it, or switch the EKF to yaw rate only (one line in `ekf.yaml`).

## Still to decide

| Item | Options | Notes |
|---|---|---|
| Drive motors | e.g. JGA25-370 or Pololu 25D/37D gearmotors with hall encoders | see the requirements above; 12 V types are common |
| Motor driver | TB6612FNG (small, up to ~1.2 A per motor), or a larger driver for bigger motors | match it to the motor's stall current |
| Microcontroller | Raspberry Pi Pico or ESP32 | runs PWM and counts encoder ticks; talks to the Pi over USB serial (simple node on the Pi) or runs micro-ROS |
| IMU | BNO055 (onboard fusion), ICM-20948, MPU-6050 (cheapest; yaw rate only) | see *IMU heading* above |
| Battery | 3S Li-ion (11.1 V) or 2S/3S LiPo | rough draw is 15–20 W (Pi 4 up to 7.5 W, lidar about 2.5 W, motors the rest), so about 35 Wh gives 1.5–2 h |
| Power conversion | 5 V buck, at least 5 A, for the Pi and the lidar; motors straight off the battery through the driver | the Pi 4 needs a clean 5 V at 3 A, or it throttles |
| Power safety | main switch, fuse, an emergency stop that cuts motor power | |
| Lidar | RPLidar A1 | already the plan |
| Camera | Pi Camera Module v2 or a clone; a USB webcam for the first prototype | only on camera robots |
| Compute | Pi 4 (first robot), Pi 5 (Humble in Docker), Jetson Nano | if the Pi 4 can't run Nav2 too, Nav2 runs on the PC and the Pi runs only the drivers |
| Chassis | 3D printed | battery low and centred for stability; easy access to the Pi and the battery; mounting holes for the lidar and camera |

## Bring-up order

Build one robot first, and test each step before the next:

1. **Drive:** motors, driver, microcontroller, then teleop through `cmd_vel`.
2. **Odometry:** drive 1 m and turn 360°, and compare against the reported odometry.
3. **IMU and EKF:** fuse on real data.
4. **Lidar:** map a room with SLAM, the same way as in sim.
5. **Nav2:** navigate on that map by itself.
6. **Camera and tag:** print a home tag and run the tag localizer.
7. **Second robot:** run the dispatcher on both.
