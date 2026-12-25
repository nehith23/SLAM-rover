# rover_slam

RTAB-Map on wheel plus gyro odometry. The EKF supplies motion, the camera supplies the 2D grid and loop closures.

```bash
sudo apt install ros-humble-rtabmap-ros

ros2 launch rover_slam slam.launch.py sim:=true     # Gazebo, RTAB-Map and RViz
ros2 run rover_slam map_tour                        # second terminal, on a freshly started sim
```

`map_tour` drives a fixed loop round the room, scores the map against the world file, and saves
`room_map.pgm`, `.yaml`, `.png` and `room_paths.csv` in the current folder.

## Result in simulation, with Gazebo's perfect depth

| Measure | Run 1 | Run 2 |
|---|---|---|
| Path error, EKF alone | 31 mm RMS | 9 mm RMS |
| Path error, SLAM | 14 mm RMS | 15 mm RMS |
| Wall cells within 75 mm of a real surface | 100 % | 100 % |
| Open floor mapped | 98 % | 98 % |

SLAM does not reliably beat plain odometry here: the room is small and the simulated floor has no slip.

**The real rover has no depth camera.** These numbers are the ceiling. The learned mono depth run replaces
`depth_topic`, and the gap between the two is the depth model's error.

## What went wrong first

SLAM was worse than plain odometry: 59 mm on a recorded run. Scoring every loop closure against the true motion showed
most were right to about 2 mm, but a few, mostly matched from about 1.6 m apart, were 50 to 120 mm wrong.
`RGBD/MaxLoopClosureDistance: 1.0` rejects those, and the same recording then gave 14 mm.
