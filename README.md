# UR5e vision-guided pick-and-place in simulation

A ROS 2 Jazzy system in which a UR5e arm in Gazebo receives an order naming shelf items,
locates them with a fixed RGB-D camera and a trained neural network, plans with MoveIt 2,
and picks and places them with a two-finger parallel gripper.

Demo video: _link to be added_

## Contents

| Package | Purpose |
| --- | --- |
| `retail_sim` | Gazebo world (shelf, 3 items, RGB-D camera, drop bin), UR5e + gripper description, controller config, MoveIt launch, system launch files |
| `retail_planning` | `scene_setup` (world file -> MoveIt planning scene), `goto_pose` / `goto_joints` (MoveIt goal helpers and test CLIs) |
| `retail_perception` | Camera model, dataset collection, model training and evaluation, live `item_locator` node |
| `retail_orchestrator` | `order_manager`: turns an order into perception, motion and gripper steps |
| `retail_interfaces` | `Order.msg` (`string order_id`, `string[] items`) |

## Requirements

- Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic
- Universal Robots ROS 2 packages, MoveIt 2 and the Gazebo bridge:

```bash
sudo apt install ros-jazzy-ur ros-jazzy-ur-simulation-gz ros-jazzy-moveit ros-jazzy-ros-gz ros-jazzy-py-trees
```

- A Python virtual environment for perception (PyTorch, OpenCV), with access to the ROS Python packages:

```bash
python3 -m venv --system-site-packages ~/venvs/perception
~/venvs/perception/bin/pip install torch opencv-python numpy
```

No GPU is needed.

## Build

```bash
source /opt/ros/jazzy/setup.bash
mkdir -p ~/ur5e_ws/src && cd ~/ur5e_ws/src
git clone <repository-url> .
cd ~/ur5e_ws
rosdep install --from-paths src --ignore-src -y   # any missing ROS dependencies
colcon build
source install/setup.bash
```

Source `~/ur5e_ws/install/setup.bash` in every new terminal (or add it to `~/.bashrc`).

Trained model weights: `retail_perception/models/itemnet.pt`. Copy them to the default location:

```bash
mkdir -p ~/models && cp ~/ur5e_ws/src/retail_perception/models/itemnet.pt ~/models/
```

## Run

```bash
# whole system: Gazebo, MoveIt 2 + RViz, camera bridge, planning scene, perception, orchestrator
ros2 launch retail_sim retail_system.launch.py
# faster, without the Gazebo window (RViz still shows the robot):
ros2 launch retail_sim retail_system.launch.py gazebo_gui:=false
```

When `order_manager ready` appears, send an order from a second terminal:

```bash
source ~/ur5e_ws/install/setup.bash
ros2 topic pub --once /order retail_interfaces/msg/Order "{order_id: 'demo', items: ['pill_vial']}"
ros2 topic echo /order_status
```

Item names: `cereal_box`, `glass_jar`, `pill_vial`. Unknown names are reported and skipped.

| Launch argument | Default | Purpose |
| --- | --- | --- |
| `gazebo_gui` | `true` | `false` runs Gazebo headless (much faster under software rendering) |
| `software_gl` | `true` | forces software OpenGL (llvmpipe); needed on WSL2, where the GPU driver crashes the Gazebo GUI |
| `perception_python` | `~/venvs/perception/bin/python` | interpreter used for `item_locator` |
| `start_delay` | `15.0` | seconds to wait for Gazebo and MoveIt before starting the task nodes |
| `attempts` | `6` | tries per motion step |
| `use_perception` | `true` | use camera detections; `false` uses nominal item positions |

## ROS interfaces

| Name | Kind | Type | From -> to |
| --- | --- | --- | --- |
| `/order` | topic | `retail_interfaces/Order` | user -> `order_manager` |
| `/order_status` | topic | `std_msgs/String` | `order_manager` -> user |
| `/shelf_camera/image`, `/shelf_camera/depth_image`, `/shelf_camera/camera_info` | topics | `sensor_msgs/Image`, `CameraInfo` | Gazebo (via `ros_gz_bridge`) -> `item_locator` |
| `/perception/<item>` | topic | `geometry_msgs/PoseStamped` (frame `base_link`) | `item_locator` -> `order_manager` |
| `/move_action` | action | `moveit_msgs/MoveGroup` | `order_manager` -> `move_group` |
| `/compute_ik`, `/compute_cartesian_path` | services | MoveIt | `order_manager` -> `move_group` |
| `/execute_trajectory` | action | `moveit_msgs/ExecuteTrajectory` | `order_manager` -> `move_group` |
| `/apply_planning_scene` | service | `moveit_msgs/ApplyPlanningScene` | `scene_setup`, `order_manager` -> `move_group` |
| `/gripper/command` | topic | `std_msgs/Float64` (finger position, 0 open .. 0.045 m closed) | `order_manager` -> Gazebo finger controllers |
| `/joint_states` | topic | `sensor_msgs/JointState` | `joint_state_broadcaster` -> all |

## order_manager parameters

| Parameter | Default | Meaning |
| --- | --- | --- |
| `finger_length` | 0.15 m | tool0 to grasp centre |
| `finger_tip` | 0.18 m | tool0 to fingertips |
| `clearance` | 0.02 m | fingertip gap to the item's front face at pre-grasp |
| `attempts` | 3 (6 from the launch file) | tries per motion step |
| `use_perception` | true | use camera detections, else nominal positions |
| `max_age` | 30 s | oldest detection accepted |

## World

| Element | Pose / size | Notes |
| --- | --- | --- |
| Shelf | centre (0.75, 0, 0); boards x 0.60-0.88 m | board tops at z = 0.10 / 0.40 / 0.65 m |
| Cereal box | (0.74, 0, 0.226); 0.19 x 0.07 x 0.25 m; 0.30 kg; mu 0.8 | bottom board |
| Glass jar | (0.74, 0, 0.461); cylinder r 0.0375, h 0.12 m; 0.35 kg; mu 0.3 | middle board, semi-transparent |
| Pill vial | (0.74, 0, 0.681); cylinder r 0.015, h 0.06 m; 0.03 kg; mu 0.6 | top board |
| Shelf camera | (0, 0.45, 0.70), pitch 0.342, yaw -0.695 rad | RGB-D, 640 x 480, HFOV 1.2 rad, 2 Hz |
| Packing table + drop bin | (-0.20, -0.40), beside and behind the robot; table top z = 0.25 m; bin 0.36 x 0.36 x 0.15 m | items are dropped from above; outside the camera view |
| Room | tiled floor, walls at the back, front and right; left side open | visual only |
| Decoration | stacked storage boxes (back-right corner), yellow floor tape around the robot cell | visual only, outside the camera view |

Every box and cylinder collision in `retail_shelf.sdf` is loaded into the MoveIt planning scene by `scene_setup`.

## Troubleshooting

- **Gazebo GUI crashes on WSL2:** keep `software_gl:=true` (default).
- **Shelf not drawn in RViz:** RViz can start after the scene is loaded. Re-run `ros2 run retail_planning scene_setup`, or toggle *MotionPlanning > Scene Geometry > Show Scene Geometry*.
- **Robot starts in collision / plans refused:** restart the launch; avoid RViz *Plan & Execute* while an order runs.

## How it works

1. **Simulation:** `ur_simulation_gz` spawns the UR5e (with the gripper on `tool0`) into `retail_shelf.sdf`. ros2_control runs the `scaled_joint_trajectory_controller`; each finger has a Gazebo position controller commanded on `/gripper/command`.
2. **Planning:** MoveIt 2 `move_group` with OMPL (RRTConnect) and KDL IK. `scene_setup` loads every collision shape of the world file into the planning scene. Approach and retreat are straight Cartesian paths.
3. **Perception:** `item_locator` runs a small heatmap network (`ItemNet`) on each RGB frame to find each item's centre pixel, reads the depth there, and back-projects to `base_link` using the known camera pose. Detections are published on `/perception/<item>`.
4. **Orchestration:** `order_manager` runs a py_trees behaviour tree per item: locate, open gripper, pre-grasp, linear approach, grasp, linear retreat, lift, move to the bin, release, home. Every motion has a retry decorator; if a step still fails, a recovery branch opens the gripper, backs out of the shelf and returns home, and the item is reported as failed. The tree is printed to the log at the first order.

## Perception training

With the simulation running:

```bash
~/venvs/perception/bin/python -m retail_perception.collect_data --ros-args -p count:=300   # auto-labelled frames in ~/dataset
~/venvs/perception/bin/python -m retail_perception.train_model     # writes ~/models/itemnet.pt
~/venvs/perception/bin/python -m retail_perception.evaluate_3d     # 3D error on the validation split
```

## Third-party sources

The robot, driver, MoveIt configuration and Gazebo integration are the official Universal Robots ROS 2 packages, installed with apt and not included here. Three files are adapted from them and keep their BSD-3-Clause attribution: `retail_sim/config/ur5e_gripper_controllers.yaml` and `retail_sim/urdf/ur5e_gripper.urdf.xacro` (from `ur_simulation_gz`), and `retail_sim/launch/retail_moveit.launch.py` (from `ur_moveit_config`).

## Known limitations

- Item orientation is assumed upright and unrotated; only the position is measured.
- The network was trained on 300 rendered frames from one fixed camera and lighting setup.
- Some motions need two or more planning attempts (the orchestrator retries them).
- Under software rendering the simulation runs at about half real time.
