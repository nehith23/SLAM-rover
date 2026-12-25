# rover_depth

Depth from one ordinary camera: Depth Anything V2 (Metric Indoor, Small) corrected with the floor.

The network gets shapes right and sizes wrong, by a different factor in every view. The rover's camera is level
and always 74.6 mm above the floor, so the floor's true depth is known in every image row.

1. **Scale.** Stretch each image so its floor lands on the true floor.
2. **Contacts.** In each column, find the row where the floor stops. Whatever stands there touches the floor, so its
   distance is known too. Furniture on feet is the exception, and is detected and left alone.

## Result on 40 simulated views of the room

| | Mean depth error |
|---|---|
| Network as it is | 120 % |
| Scaled by the floor, per frame | 13 % |
| Scaled, plus contacts | 5 % |

The settings were tuned on these same 40 views, so expect a little worse elsewhere.

First live drives in the simulated room with camera-only depth: 73 % of wall cells within 75 mm of a real surface,
93 % of the open floor mapped, and 4 of 4 navigation goals reached.

It needs a flat floor and a level camera, and it skips frames where no floor is visible.

## Setup, once

```bash
sudo apt install python3-venv
python3 -m venv --system-site-packages ~/rover_depth_env
~/rover_depth_env/bin/pip install --upgrade pip
~/rover_depth_env/bin/pip install torch "transformers>=4.45,<5"
~/rover_depth_env/bin/pip install --ignore-installed "pillow>=10,<12" typing_extensions
```

Put `config.json`, `preprocessor_config.json` and `model.safetensors` from
[the model page](https://huggingface.co/depth-anything/Depth-Anything-V2-Metric-Indoor-Small-hf)
in `~/SLAM-rover/models/depth_small`. Never run `colcon build` with that environment active.

## Run

```bash
ros2 launch rover_slam slam.launch.py sim:=true mono_depth:=true
ros2 run rover_depth depth_eval        # scores it against Gazebo's true depth while the rover drives
```

About 29 ms per frame for the network on an RTX 4070 Laptop GPU.
