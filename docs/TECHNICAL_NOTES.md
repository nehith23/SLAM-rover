# Technical Edge Cases & Design Decisions

Extracted from project handoff for quick reference during debugging and design phases.

---

## 1. Monocular SLAM & Occupancy Grid Synthesis

**Problem:** ORB-SLAM3 (monocular-inertial) outputs sparse 3D feature points, not dense depth. Nav2's costmap expects a 2D occupancy grid.

**Options:**
1. **Ground-plane projection** (simpler, faster)
   - Project 3D feature points onto an assumed ground plane (e.g., z = 0)
   - Threshold by height; points above/below become obstacles/free space
   - Fast, minimal compute; accuracy depends on floor flatness and camera pitch stability

2. **Depth estimation** (more robust)
   - Use RTAB-Map's `Mem/StereoFromMotion` mode (depth from motion)
   - Or run a separate depth-projection node (e.g., lightweight CNN or triangulation)
   - Higher compute cost; works on textured *and* textureless floors

**Decision:** TBD in Phase 2. Choose before SLAM stack lock-in.

**Impact on Phase 2:** If choosing option 2, need CPU headroom for depth estimation on your host PC; may need to downsample SLAM output or run depth at lower frequency.

---

## 2. Time Synchronization — The Silent EKF Killer

**Problem:** `robot_localization`'s EKF assumes accurate timestamps. USB-serial links (especially buffered ones) introduce latency jitter. If IMU timestamps are stale relative to camera frames, the filter's prediction step lags, and covariance silently grows without obvious error messages.

**Symptoms (appear in Phase 3):**
- Fused trajectory drifts even though covariances look reasonable
- EKF "trusts" the camera more than intended (covariance ratio off)
- No obvious error; just bad trajectory

**Fix (implement in Phase 1):**
- ESP32 appends `micros()` timestamp to *every* IMU packet
- Format: `IMU_data, timestamp_microseconds` in serial protocol
- ROS 2 serial bridge (micro-ROS or custom) preserves this timestamp in ROS message header
- Verify latency: plot incoming IMU timestamps on host, should show steady 50-100 Hz (if IMU rate is 100 Hz), no large gaps

**Testing in Phase 1:**
- Histogram of inter-packet time deltas — should be tight Gaussian around nominal rate (±10%)
- Check ROS header timestamps vs. wall-clock time — lag should be stable, <100ms

---

## 3. Rolling Shutter Distortion & Angular Velocity Limits

**Problem:** Cheap CMOS webcams scan top-to-bottom, not all-at-once. Fast rotation ("yaw" commands) warp the image top-to-bottom ("jello effect"), breaking feature matching.

**Logitech C270 specific:**
- Typical scan time: ~15-20 ms per frame (CMOS, not global shutter)
- At 30 FPS: 33 ms frame interval → warping visible on turns > ~15°/sec (rough estimate)

**Proposed fix:** cap angular velocity in Nav2 DWA local planner params
- `max_rot_vel: 0.3 rad/sec` (roughly 17°/sec) as starting point
- **Important:** resolution downsampling does NOT reliably shorten scan time
  - Many cheap sensors just crop/downsample on the USB bridge, not on the focal plane
  - Scan time stays ~15-20ms even at 640×480 vs. 1280×720
- Test actual warping at target angular speeds in Phase 1 with a test video before trusting resolution capping

**Phase 1 validation:**
- Record video of a high-contrast grid at your target max angular velocity
- Look for diagonal warping artifacts
- If visible, lower `max_rot_vel` further or reconsider camera choice

---

## 4. Encoder Odometry & Motor Slip

**Assumption:** wheel encoder ticks correlate linearly to distance traveled.

**Reality:** smooth floors (linoleum, tile) cause slip, especially on acceleration/deceleration.

**Why it matters:** Wheel odometry drift (Phase 2 baseline) is used as the EKF process model. Large slip → larger Q (noise) → EKF trusts camera more. This is correct behavior, but undiagnosed slip can look like a sensor failure.

**Phase 1 prep:**
- Measure wheel circumference (tape, rotate wheel, mark start/end)
- Record encoder ticks over a known distance (e.g., 1 meter, hand-measured on known flat floor)
- Calculate actual ticks/meter; compare to datasheet
- Repeat on your robot's *intended* flooring (carpet, tile, whatever)
- If slip is >5% on carpet, consider lower `vx_process_noise` (tighter encoder trust) or traction improvements (wheel material, floor testing protocol)

---

## 5. Camera Intrinsic Calibration

**Why:** Monocular SLAM's scale and feature matching depend on knowing the camera's focal length, principal point, and distortion coefficients. Wrong calibration → wrong scale, wrong feature locations → SLAM diverges.

**Logitech C270 baseline:**
- Cheap CMOS, likely has barrel distortion (straight lines curve outward)
- Focal length ≈ 1.7-1.8 mm (hardware); effective pixels-per-radian varies with USB resolution

**Phase 1 workflow:**
1. Print or display a checkerboard (8×6 or larger, ~50mm squares)
2. Record ~20 images at different angles (rotate board in front of camera)
3. Run OpenCV `calibrateCamera()` (typical calibration script in `calibration/`)
4. Output: intrinsic matrix K, distortion coefficients (k1, k2, p1, p2)
5. Validate: undistort an image, verify straight lines stay straight

**Storage:** save to YAML, load in SLAM launch config

---

## 6. IMU Sensor Fusion: Gyro Bias & Calibration

**Problem:** MPU6050's gyroscope has a built-in bias (~±40°/sec worst-case, but typically ~2-5°/sec). Bias drift is temperature-dependent.

**Why it matters:** EKF's gyro-based prediction will accumulate bias error if not corrected. Over 10 minutes: ~10-50° of spurious yaw drift.

**Phase 1 solution:**
1. Power on ESP32, let IMU warm up for 30 sec (temperature stabilize)
2. Keep robot still; collect 100 samples of gyro output
3. Average to find bias; subtract from all subsequent readings
4. Periodically recalibrate (every session start, or if temperature changes)

**Phase 3 tuning:**
- EKF's process noise (Q matrix for gyro) should be tuned to trust this bias-corrected gyro heavily (low Q)
- If EKF seems to ignore gyro readings, first check if bias was subtracted

---

## 7. ROS 2 TF Tree & Rigid Body Transforms

**Setup needed before Phase 2:**
```
map
  └── odom
       └── base_link
            └── imu_link
            └── camera_link
```

- `map → odom`: SLAM pose (global, absolute)
- `odom → base_link`: wheel odometry (local, drift-prone)
- `base_link → camera_link`: known extrinsic calibration (distance from wheel center to camera)
- `base_link → imu_link`: known extrinsic calibration (distance from wheel center to IMU)

**Why it matters:** SLAM expects camera pose relative to map. EKF publishes odometry (base_link in odom frame). Costmap needs base_link in map. Mismatch = entire stack breaks silently.

**Phase 1 measurement:**
- Measure camera position relative to wheel center (tape measure, CAD model)
- Measure IMU position relative to wheel center
- Hard-code these in launch file (or URDF if you want to be fancy)

---

## 8. Choose Your SLAM Stack Early

**ORB-SLAM3 (mono-inertial)**
- Pros: state-of-the-art feature matching, loop closure
- Cons: sparse output, needs occupancy grid synthesis, academic code (less polished)
- ROS 2 wrapper: orb_slam3_ros2 or community forks (check licenses)

**RTAB-Map (visual-inertial)**
- Pros: denser output (can generate depth from motion), YAML config, production-ready ROS 2 integration
- Cons: slightly slower feature matching than ORB-SLAM3, less aggressive loop closure
- ROS integration: official `rtabmap_ros` package (Humble/Iron compatible)

**Recommendation for this build:** RTAB-Map, because denser output + ROS integration maturity outweigh ORB-SLAM3's tracking prowess for a solo project with limited debug time.

**Lock-in point:** Phase 2, week 1. This choice cascades into launch configs, occupancy grid synthesis, and EKF tuning constants.

---

## 9. Ground Robot Dynamics (Differential Drive)

**Your platform:** 2 wheels (left/right), 1 caster — differential drive kinematics.

**Forward kinematics (encoder → pose):**
- Left encoder ticks → left wheel distance traveled
- Right encoder ticks → right wheel distance traveled
- Wheel separation (measured in Phase 1) determines turn radius
- ROS nav2 expects `/odom` topic with pose + twist

**Inverse kinematics (cmd_vel → motor PWM):**
- Desired linear velocity (v_x) + angular velocity (v_z) → target wheel speeds (ω_L, ω_R)
- Apply open-loop motor PWM, then feedback-correct with encoder ticks (if you want closed-loop control)
- For simplicity in Phase 1: open-loop is fine; Phase 2+ add PID control if tracking is poor

**Phase 1 validation:**
- Command 50% PWM to left wheel, measure velocity (distance/time)
- Repeat for right wheel
- Compare: are both wheels the same speed at same PWM? (if not, later Phase 3 EKF will compensate, but know it)

---

## 10. Sketch: Signal Flow (Phases 1-4)

```
┌──────────────────┐
│  USB Webcam      │
│  (30 FPS, 640x480) ──── ROS 2 driver → /camera/image_raw
└──────────────────┘      + intrinsic params (YAML)

┌──────────────────┐
│  MPU6050 IMU     │
│  (100 Hz)        │ ──── Serial → ROS 2 bridge → /imu/data
└──────────────────┘      (timestamp each packet)

┌──────────────────┐
│  Wheel Encoders  │
│  (on motor shafts)──── Serial (or GPIO) → ROS 2 driver → /odom
└──────────────────┘      + wheel radius, separation (YAML)

         ┌─────────────────────────────────────┐
         │     [ SLAM Node ]                   │
         │  (ORB-SLAM3 or RTAB-Map)           │
         │  Inputs: /camera/image_raw          │
         │  Outputs: /tf (map → camera)        │
         │           /sparse_cloud (optional)  │
         └─────────────────────────────────────┘
                         ▼
         ┌─────────────────────────────────────┐
         │  [ Occupancy Grid Synthesis ]       │
         │  (if needed; project sparse → 2D)   │
         │  Outputs: /map                      │
         └─────────────────────────────────────┘
                         ▼
         ┌─────────────────────────────────────┐
         │  [ EKF (robot_localization) ]       │
         │  Inputs: /imu/data, /odom, /tf      │
         │  Fuses → /odometry/filtered         │
         │          /tf (base_link refined)    │
         └─────────────────────────────────────┘
                         ▼
         ┌─────────────────────────────────────┐
         │  [ Nav2 Planner ]                   │
         │  Inputs: /map, /tf, goal pose       │
         │  Outputs: /cmd_vel                  │
         └─────────────────────────────────────┘
                         ▼
         ┌─────────────────────────────────────┐
         │  [ Motor Controller (ESP32) ]       │
         │  Inputs: /cmd_vel (ROS → serial)    │
         │  Outputs: PWM to motor driver       │
         └─────────────────────────────────────┘
```

This flow assumes Phase 3 (EKF fusion) is active. Phase 2 skips EKF.

---

## 11. Testing & Validation Approach

**Phase 1:**
- Multimeter: continuity on every connection before power-on
- Serial monitor: IMU I2C scan, motor PWM via oscilloscope or encoder feedback

**Phase 2:**
- Record a dataset (video + IMU + encoders) of a simple loop
- Run SLAM offline, check pose graph for drift
- Visual inspection: does the last pose estimate close the loop?

**Phase 3:**
- Same dataset, overlay three trajectories: (unfused SLAM, wheel-only, EKF)
- Measure ground-truth with tape measure (hand-measured reference path)
- Compute RMSE for each trajectory
- Tune Q/R to optimize RMSE (the empirical heart of Phase 3)

**Phase 4:**
- Record robot navigating a real room (manual teleoperation first)
- Check for collisions with unmapped obstacles
- Test local planner recovery (stuck, backing up, replanning)

---

## 12. Cost & Time Estimates (Revisited)

| Phase | Duration | CPU/Hardware Risk | Content Quality |
|---|---|---|---|
| Phase 1 | 1.5-2 weeks | Low (wiring only) | High (bug catch, calibration) |
| Phase 2 | 2-2.5 weeks | **High** (SLAM, driver issues) | Highest (failure stories) |
| Phase 3 | 1.5-2 weeks | Medium (tuning, compute) | **Centerpiece** (drift plot, covariance insight) |
| Phase 4 | 1.5 weeks | Low (Nav2 config) | High (demo, real-time footage) |
| Phase 5 | 1.5-2 weeks | Medium (speech, person detect) | High (shareable, voice demo) |

**Why Phase 2 is risky:** SLAM + ROS 2 integration + live camera = many moving parts, package version conflicts, dataset overfitting. Expect 20-30% time overrun here.

**Why Phase 3 is the centerpiece:** This is where raw sensor streams become a *usable* state estimate. The tuning story (why you chose Q = X, why R = Y, what broke first) is more valuable than clean code.
