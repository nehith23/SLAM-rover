# rover_localization

Wheel plus gyro odometry. The same nodes and config run in simulation and on the rover.

```
/wheel_states  -> wheel_odometry -> /wheel/odom --+
                                                  +-> ekf_node -> /odometry/filtered, TF odom -> base_footprint
/imu/data_raw  -> gyro_bias      -> /imu/data   --+
```

```bash
sudo apt install ros-humble-robot-localization python3-matplotlib

ros2 launch rover_localization rover.launch.py sim:=true               # furnished room
ros2 launch rover_localization rover.launch.py sim:=true world:=open   # bare floor
ros2 run rover_localization square_test                                # needs world:=open, freshly started
```

Keep the rover still for the first 2 seconds, while it measures the gyro's resting offset.

## Result in simulation

3 m square, 12 m driven, with a 0.5 % wheel mismatch and a 1.1 deg/s gyro offset added on purpose:

| Estimate | Position error | Heading error |
|---|---|---|
| Wheels only | 952 mm (7.9 %) | -24.5 deg |
| EKF, wheels + gyro | 4 mm (0.04 %) | +0.1 deg |

The real rover will do worse: the simulated floor has no slip, and the simulated gyro offset never drifts.
