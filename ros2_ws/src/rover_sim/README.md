# rover_sim

The rover in Gazebo Fortress. It publishes the same topics, rates and frames as `rover_bridge`, so the
EKF, SLAM and Nav2 configs can be shared between simulation and hardware.

## Install, build, run

```bash
sudo apt install ros-humble-ros-gz ros-humble-xacro ros-humble-robot-state-publisher \
                 ros-humble-teleop-twist-keyboard
cd ~/SLAM-rover/ros2_ws
colcon build && source install/setup.bash

ros2 launch rover_sim sim.launch.py                  # add gui:=false for no window
ros2 run teleop_twist_keyboard teleop_twist_keyboard # second terminal; press z until speed is about 0.2
ros2 run rover_sim drive_check                       # acceptance test, on a freshly started sim
```

## Topics

| Topic | Rate | Notes |
|---|---|---|
| `/wheel_states` | 50 Hz | Rounded to whole encoder counts |
| `/imu/data_raw` | 200 Hz | Noise and ranges read from `rover_bridge/config/bridge.yaml` |
| `/camera/image_raw`, `/camera/camera_info` | 30 Hz | 640x480 |
| `/camera/depth/image_raw` | 30 Hz | Perfect depth. The real rover has none; baseline only |
| `/sim/ground_truth` | 50 Hz | True pose, for scoring only |
| `/cmd_vel` | | Input, capped at 0.30 m/s and 2.0 rad/s |

## Not realistic yet

- Masses, motor torque and top speed are estimates.
- Gyro bias (1.1 deg/s) and wheel mismatch (0.5 %) are guesses, set in `launch/sim.launch.py`.
- No bias drift, clock error, rolling shutter, auto exposure or lens distortion.
- Field of view comes from the 1280x720 calibration. Update `CAM_HFOV` in `launch/sim.launch.py`
  after recalibrating at 640x480.

To change the room, edit and run `tools/make_room.py`.
