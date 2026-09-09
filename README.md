# Visual SLAM Rover — Autonomous Room Mapping Robot

A small wheeled robot that autonomously maps unknown rooms and navigates using visual-inertial SLAM (monocular camera + IMU), no LiDAR. Built with an ESP32, MPU6050 IMU, USB webcam, and motor controller for autonomous navigation and voice-controlled pet mode (stretch goal).

## Quick Status

**Phase 1 (Calibration/Wiring):** Complete
- ESP32 power rail and MPU6050 wiring verified ✓
- TB6612FNG motor driver soldered and continuity-tested ✓
- Logitech C270 calibrated; ROS camera-info output ready ✓
- Both N20 encoder signal paths validated with full quadrature decoding ✓
- Timestamped encoder firmware and ROS `/wheel_states` publisher tested ✓

**Current milestone:** Transitioning from Phase 1 validation to chassis completion and Phase 2 SLAM setup.

## Hardware

- ESP32 DevKitC-32D (WROOM-32D)
- MPU6050 IMU (GY-521)
- Logitech C270 USB webcam
- TB6612FNG motor driver
- N20 gear motors with magnetic encoders
- 18650 battery cells and holder

## Project Structure

- `firmware/` — ESP32 code (motor control, IMU streaming)
- `ros2_ws/src/` — ROS 2 packages, SLAM launch configs, EKF, Nav2 parameters
- `wheel_odometry_node.py` — temporary standalone ROS 2 wheel-state publisher
- `cad/` — Chassis and mount designs
- `calibration/` — Camera intrinsics, calibration scripts
- `docs/` — Build log, phase writeups, analysis plots

## Phase Timeline

1. **Phase 1** (1.5-2 weeks): Calibration, wiring, sensor validation
2. **Phase 2** (2-2.5 weeks): SLAM tracking (monocular-inertial)
3. **Phase 3** (1.5-2 weeks): EKF fusion (wheel odom + IMU + SLAM)
4. **Phase 4** (1.5 weeks): Nav2 autonomous navigation
5. **Phase 5** (1.5-2 weeks): Voice control + pet mode (stretch)

**Total estimate:** 7-9 weeks at 15-20 hrs/week (with buffer for hardware delays).

## Key Technical Notes

See `docs/PHASE1_LOG.md` and project handoff for technical edge cases:
- Monocular SLAM produces sparse points; occupancy grid synthesis needed
- Time synchronization critical for EKF (ESP32 timestamps on all IMU packets)
- Rolling shutter distortion risk on cheap CMOS cameras

## Next Steps

- [ ] Measure and record wheel radius and track width
- [ ] Finalize the custom chassis deck and rigid camera+IMU mount
- [ ] Create a ROS 2 package for the wheel publisher
- [ ] Add measured differential-drive `/odom` and TF
- [ ] Start camera/IMU integration and select the Phase 2 SLAM stack
