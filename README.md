# Visual SLAM Rover

A small two-wheeled robot that maps a room and drives itself around it using **one ordinary webcam**, a cheap IMU and wheel encoders. No LiDAR and no depth sensor.

**The full pipeline works in simulation. The real rover is still being built.** The software is written so the same nodes and configs run on both.

![The simulated room, with the rover on the floor](docs/results/room.jpg)

## What it does today, in simulation

| Map made from the camera alone | Navigation on that map |
|---|---|
| ![Camera-only map with the true furniture outlines](docs/results/map_camera_only.png) | ![Path driven through four goals](docs/results/nav_camera_only.png) |
| Black: what the rover mapped. Orange: where things really are. | Dotted: the plan before a box was dropped on it. Blue: what the rover drove. |

Everything is scored against the simulator's true positions, by test programs in this repo.

| | Camera only | Simulator's perfect depth |
|---|---|---|
| Path error while mapping | 8 mm RMS | 15 mm RMS \* |
| Wall cells within 75 mm of a real surface | 85 % | 100 % |
| Open floor mapped | 96 % | 98 % |
| Navigation goals reached | 4 of 4, in both runs | 4 of 4 |
| Closest the body came to anything | 86 mm and 129 mm | 149 mm |

\* Measured before the gyro fix described below, so the two path errors are not a fair comparison.

These are single runs in one 5 x 4 m room, and I tuned the depth correction in that same room. They show that the approach works, not how the real rover will perform.

## How a single camera gives real distances

RTAB-Map needs depth and the rover has none, so a neural network (Depth Anything V2, Metric Indoor, Small) estimates it from each image. It gets shapes right and sizes wrong: in this simulated room its distances were off by **120 %** on average, by a different factor in every view.

The fix is the floor. The camera is level and always 74.6 mm above it, so the true distance to the floor is known in every image row.

| Step | Mean depth error, 40 views |
|---|---|
| Network as it is | 120 % |
| Stretch each image so its floor lands on the true floor | 13 % |
| Also use the row where each object meets the floor | 5 % |

Details and limits are in [`rover_depth`](ros2_ws/src/rover_depth).

## Three problems worth reading about

- **SLAM made things worse than plain odometry.** I scored every loop closure against the true motion. Most were right to a couple of millimetres, but a few, mostly matched from about 1.6 m apart, were 50 to 120 mm wrong. Rejecting closures from more than 1 m away took the path error on the same recording from 59 to 14 mm.
- **Heading drift that changed from run to run.** The node that measures the gyro's resting offset was letting the first moments of each turn into its "standing still" average, because wheel data arrives late. New samples now wait 0.3 s before they count. Drift over a 40 s drive went from up to 0.5 degrees to 0.02.
- **Gazebo Fortress reports the wrong camera intrinsics.** It published fx = 277 for a 640 px wide image where the true value is 715. The map would have been bent with no error message.

## Why not visual-inertial SLAM

The original plan was monocular visual-inertial SLAM. I changed it before building anything, for three reasons:

1. **Scale.** A ground rover driving straight lines and arcs is exactly the motion where monocular VIO loses metric scale. Wu et al., *VINS on Wheels* (ICRA 2017), show this and fix it with wheel encoders.
2. **Initialisation.** Mono-inertial initialisation needs varied acceleration. A slow rover on a flat floor gives almost none.
3. **Sensors.** The C270 has a rolling shutter, auto exposure and no trigger, and the MPU6050 is noisy. Under VIO that combination means weeks of tuning.

The new split: **wheel odometry + gyro** in an EKF for motion, **camera** for the map and loop closures. The depth network takes about 29 ms per frame on a laptop RTX 4070.

## How it fits together

The simulator publishes the topics the real sensor bridge publishes, so everything after that point is shared. `sim:=true` or `sim:=false` picks the source.

```mermaid
flowchart LR
  SIM["Gazebo (rover_sim)"] --> T["/wheel_states 50 Hz<br/>/imu/data_raw 200 Hz<br/>camera 640x480"]
  HW["ESP32 (rover_bridge)"] --> T
  T --> EKF["Wheels + gyro EKF<br/>(rover_localization)"]
  T --> DEP["Learned depth + floor<br/>(rover_depth)"]
  EKF --> RTAB["RTAB-Map<br/>(rover_slam)"]
  DEP --> RTAB
  RTAB --> NAV["Nav2<br/>(rover_nav)"]
  DEP --> NAV
```

On hardware, the webcam driver is not wired into the launch files yet.

## Status

| Part | Status |
|---|---|
| Calibration and wiring | Done |
| Sensor bridge | Running on the breadboard: IMU 200 Hz, encoders 50 Hz, zero checksum errors |
| Simulation: model, EKF, SLAM, Nav2, camera-only depth | **Done, December 2026** |
| Chassis | First print done, revision 1 in progress |
| Motors under software control | Not started |
| SLAM and navigation on the real rover | Not started |
| Voice control and pet mode | Stretch goal |

Simulation cannot show rolling shutter, auto exposure, wheel slip, a camera that tilts as the rover moves, or real IMU drift. Those get tested on hardware.

## Run it

Ubuntu 22.04 with ROS 2 Humble.

```bash
sudo apt install ros-humble-ros-gz ros-humble-xacro ros-humble-robot-state-publisher \
  ros-humble-teleop-twist-keyboard ros-humble-robot-localization ros-humble-rtabmap-ros \
  ros-humble-navigation2 ros-humble-nav2-bringup python3-matplotlib

git clone https://github.com/nehith23/SLAM-rover ~/SLAM-rover
cd ~/SLAM-rover/ros2_ws
colcon build && source install/setup.bash
```

Map the room, then navigate on that map. Run each test on a freshly started launch, in a second terminal with the workspace sourced.

```bash
ros2 launch rover_slam slam.launch.py sim:=true
ros2 run rover_slam map_tour

ros2 launch rover_nav nav.launch.py sim:=true
ros2 run rover_nav goal_test
```

This uses the simulator's perfect depth and needs no GPU setup. For camera-only depth, follow the setup in [`rover_depth`](ros2_ws/src/rover_depth) and add `mono_depth:=true` to both launch commands.

## Hardware

| Part | Notes |
|---|---|
| ESP32 DevKitC-32D | Powered over USB from the laptop while tethered |
| MPU6050 (GY-521) | ±500 dps gyro, ±4 g accel, 200 Hz |
| Logitech C270 | Calibrated, reprojection error 0.61 px |
| TB6612FNG | Motor power from the DFR0969 5 V output |
| 2x N20 6 V 1:100 gearmotors | Magnetic quadrature encoders |
| Pololu 60 x 8 mm wheels | Track width about 142 mm |
| DFR0969 holder, 2x 18650 | Regulated 5 V for the motors |
| 3/4" ball caster | Rear |
| Printed PLA+ decks | Bambu A1 |

## Sensor bridge

- `firmware/sensor_bridge/sensor_bridge.ino`: encoders (50 Hz) and MPU6050 (200 Hz, data-ready polling) on one serial link at 921600 baud. Checksummed ASCII lines. ESP32 `micros()` timestamps taken at read time. If the IMU stops answering, it reinitialises while the encoders keep streaming.
- `ros2_ws/src/rover_bridge`: publishes `/wheel_states`, `/imu/data_raw` and `/imu/temperature`. Maps ESP32 time onto host time, subtracts the IMU filter delay, and detects ESP32 resets.
- It fixes two bugs in my first odometry node: message stamps were arrival time instead of read time, and an ESP32 reset made `micros()` jump backwards, which the node read as a rollover (a 71 minute time step and a position jump).
- It replaces `wheel_odometry_node.py` and `encoder_odometry_publisher.ino`. Those stay in the repo until the bridge is fully proven.

Run it:

```bash
cd ros2_ws
colcon build --packages-select rover_bridge
source install/setup.bash
ros2 launch rover_bridge bridge.launch.py serial_port:=/dev/ttyUSB0
```

Close the Arduino IDE first, or the serial port is busy.

## Chassis

Two decks joined by four printed posts. The bottom deck (180 x 130 mm) carries the motors in printed cradles, the battery and the electronics. The top deck (130 x 90 mm, 32 mm above) carries the camera and IMU on one printed carrier.

The first print failed in three ways:
- **Battery holes misaligned:** I measured the gap between the holes instead of centre to centre.
- **Motors loose:** the design left 0.15 mm of slack per side on the gearbox. Revision 1 grips the motor can instead.
- **Printed pegs too loose to hold the decks:** replaced by M3 screws.

Revision 1 goes through small test coupons before the full reprint.

## Open issues

- The IMU stopped answering once after an ESP32 reset. Suspected cause: the I2C bus held low. A reset test and an I2C bus-clear fix are pending.
- Encoder counts per wheel revolution (5600 assumed) need confirming with a one-turn test.
- The camera was calibrated at 1280x720 and will run at 640x480, so it needs recalibrating in that mode.
- The floor trick needs a level camera. Tilt when the real rover speeds up or brakes is not handled yet.
- The camera sees about 48 degrees ahead. Nothing protects the sides, the rear or stairs.

## Next steps

- [x] Sensor bridge streaming on hardware
- [x] Simulated rover and room, with sensors matched to the real ones
- [x] Wheel and gyro EKF
- [x] SLAM and Nav2 in simulation
- [x] The same with depth from the camera alone
- [ ] Bench: ESP32 reset test, wheel direction check, first motor test
- [ ] Chassis revision 1: measurements, test coupons, reprint
- [ ] The same pipeline on the real rover

## Repo structure

```
firmware/                 ESP32 code: sensor_bridge (current), encoder sketches (legacy)
ros2_ws/src/
  rover_bridge/           ESP32 serial link to ROS
  rover_sim/              Gazebo room, rover model, simulated sensors
  rover_localization/     wheel and gyro EKF
  rover_depth/            depth from one camera, corrected with the floor
  rover_slam/             RTAB-Map
  rover_nav/              Nav2
wheel_odometry_node.py    first wheel-state publisher (legacy)
cad/                      reserved for the chassis files
calibration/              camera intrinsics and scripts
docs/                     build log, design notes, results
```

## Write-ups

- Blog: [The chassis I researched, picked and didn't print](https://nehith.me/blog/chassis-i-researched-picked-and-didnt-print)
- Portfolio: [nehith.dev](https://nehith.dev)
- X: [@NehithSae23](https://x.com/NehithSae23)
