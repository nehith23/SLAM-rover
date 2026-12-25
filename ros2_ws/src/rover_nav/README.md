# rover_nav

Nav2 for the rover: click a goal, it plans a route and drives there, going round things that are not on the map.

```bash
sudo apt install ros-humble-navigation2 ros-humble-nav2-bringup

ros2 launch rover_nav nav.launch.py sim:=true      # uses the map saved by rover_slam's map_tour
ros2 run rover_nav goal_test                       # second terminal, on a freshly started sim
```

Or use **2D Goal Pose** in RViz: click where the rover should go and drag to set its heading.

A* global planner (NavFn), regulated pure pursuit controller. The depth image feeds both costmaps, so new
obstacles trigger a new plan.

## Result in simulation, with Gazebo's perfect depth

Four goals, with a box dropped on the planned route during the third leg:

| Measure | Result |
|---|---|
| Goals reached | 4 of 4 |
| Distance from goal when stopped | 45 to 55 mm |
| Closest the body came to anything | 157 mm |
| Closest to the surprise box | 297 mm |

The real rover has no depth camera, so on hardware the obstacle layer depends on the learned depth model.

Nav2 only avoids what the camera sees: 48 degrees ahead, nothing behind or beside. Do not run it near stairs.
