# Visual SLAM Rover

A small two-wheeled robot that maps an unknown room and navigates it using a camera, an IMU and wheel encoders. No LiDAR. An ESP32 runs the motors and sensors; ROS 2 Humble on a laptop does everything heavy. Stretch goal: a voice-controlled pet mode that follows you on command.

## Status (December 2026)

| Area | Status |
|---|---|
| Phase 1: calibration and wiring | Done (September 2026) |
| Sensor bridge: encoders + IMU on one serial link | Running on hardware: IMU 200 Hz, encoders 50 Hz, zero checksum errors |
| SLAM approach | Chosen: RTAB-Map with learned monocular depth, on wheel + gyro odometry |
| Chassis | Custom two-tier design. First print done, revision 1 in progress |
| Simulation | Next: Gazebo model of the rover publishing the same topics as the real hardware |
| Phases 2 to 5 | Not started |

## Change of approach: why not visual-inertial SLAM

The original plan was monocular visual-inertial SLAM. I changed it before building anything, for three reasons:

1. **Scale.** A ground rover driving straight lines and arcs is exactly the motion where monocular VIO loses metric scale. Wu et al., *VINS on Wheels* (ICRA 2017), show this and fix it with wheel encoders.
2. **Initialisation.** Mono-inertial initialisation needs varied acceleration. A slow rover on a flat floor gives almost none.
3. **Sensors.** The C270 has a rolling shutter, auto exposure and no trigger, and the MPU6050 is noisy. Under VIO that combination means weeks of tuning.

The new split: **wheel odometry + gyro** in an EKF for motion, **camera** for the map and loop closures. RTAB-Map needs RGB-D or stereo input, so a learned metric depth model turns each camera frame into RGB-D. It runs on the laptop GPU (RTX 4070).

## Simulation first

Before more hardware work, the whole pipeline gets built in Gazebo Fortress. The sim publishes exactly the topics the real bridge publishes, so the EKF, SLAM and Nav2 configs are written once and shared. One launch argument (`sim:=true`) switches the source.

```mermaid
flowchart LR
  SIM["Gazebo sim (rover_sim)"] --> T["/wheel_states 50 Hz<br/>/imu/data_raw 200 Hz<br/>camera 640x480"]
  HW["ESP32 + rover_bridge"] --> T
  T --> EKF["EKF: wheels + gyro"]
  T --> RTAB["RTAB-Map + learned depth"]
  EKF --> RTAB
  RTAB --> NAV["Nav2"]
```

| Stage | Done when |
|---|---|
| S0 Model and world: URDF from the chassis design, textured furnished room | Drives straight and turns in place under teleop |
| S1 Sensor parity: encoder quantisation, IMU noise matched to the real sensors | Topic rates 50 / 200 / ~30 Hz, TF tree matches the real frames |
| S2 Wheel + gyro EKF (`robot_localization`) | 3 m square driven, drift measured |
| S3 RTAB-Map in two runs: Gazebo's perfect depth first, then learned mono depth | The gap between the two maps is the depth model's error |
| S4 Nav2 on the occupancy grid | Reaches goals in the room |

What sim won't show: rolling shutter, auto exposure, real IMU noise, USB latency. Those get checked on hardware.

## Architecture

```mermaid
flowchart LR
  ENC["N20 encoders"] --> ESP["ESP32"]
  IMU["MPU6050 (I2C)"] --> ESP
  ESP --> DRV["TB6612FNG"] --> MOT["N20 motors"]
  BAT["DFR0969, 2x 18650, 5V out"] --> DRV
  ESP <-->|"serial 921600 baud"| PC["Laptop: ROS 2 Humble"]
  CAM["Logitech C270"] -->|USB| PC
```

- **ESP32:** motor PWM, quadrature encoder counting, IMU reads, timestamps at read time.
- **Laptop:** bridge node, EKF, SLAM, Nav2.
- **Camera and IMU** share one printed carrier, so the camera-to-IMU transform can't shift.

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
- The camera was calibrated at 1280x720. SLAM will run at 640x480, so it needs recalibrating in that mode, with better corner coverage.

## Phases

| Phase | Status |
|---|---|
| 1. Calibration and wiring | Done |
| Chassis | Revision 1 in progress |
| Simulation (S0 to S4) | Next |
| 2. SLAM, unfused | Built in sim first, then on hardware |
| 3. EKF fusion | Built in sim first, then on hardware |
| 4. Nav2 navigation | Built in sim first, then on hardware |
| 5. Voice control and pet mode | Stretch |

## Repo structure

```
firmware/
  sensor_bridge/                 ESP32 firmware: encoders + IMU (current)
  encoder_odometry_publisher/    encoders only (legacy)
ros2_ws/src/
  rover_bridge/                  serial bridge node (current)
  rover_sim/                     Gazebo simulation (planned)
wheel_odometry_node.py           first wheel-state publisher (legacy)
cad/                             decks, test coupons, design brief
calibration/                     camera intrinsics and scripts
docs/                            build log and write-ups
```

## Next steps

- [x] Wheel publisher as a ROS 2 package (`rover_bridge`)
- [x] IMU streaming on hardware
- [x] SLAM stack selected
- [ ] `rover_sim` S0: rover model and textured room in Gazebo Fortress
- [ ] Sim stages S1 to S4
- [ ] Bench: ESP32 reset test, wheel direction check, first motor test
- [ ] Chassis revision 1: measurements, test coupons, reprint
- [ ] `/odom` and TF from the wheel + gyro EKF

## Write-ups

- Blog: [The chassis I researched, picked and didn't print](https://nehith.me/blog/chassis-i-researched-picked-and-didnt-print)
- Portfolio: [nehith.me](https://nehith.dev)
- X: [@NehithSae23](https://x.com/NehithSae23)
