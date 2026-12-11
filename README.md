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
sudo apt install ros-jazzy-ur ros-jazzy-ur-simulation-gz ros-jazzy-moveit ros-jazzy-ros-gz
```

- A Python virtual environment for perception (PyTorch, OpenCV), with access to the ROS Python packages:

```bash
python3 -m venv --system-site-packages ~/venvs/perception
~/venvs/perception/bin/pip install torch opencv-python numpy
```

No GPU is needed.

## Build

```bash
mkdir -p ~/ur5e_ws/src && cd ~/ur5e_ws/src
git clone <repository-url> .
cd ~/ur5e_ws && colcon build && source install/setup.bash
```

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

## How it works

1. **Simulation:** `ur_simulation_gz` spawns the UR5e (with the gripper on `tool0`) into `retail_shelf.sdf`. ros2_control runs the `scaled_joint_trajectory_controller`; each finger has a Gazebo position controller commanded on `/gripper/command`.
2. **Planning:** MoveIt 2 `move_group` with OMPL (RRTConnect) and KDL IK. `scene_setup` loads every collision shape of the world file into the planning scene. Approach and retreat are straight Cartesian paths.
3. **Perception:** `item_locator` runs a small heatmap network (`ItemNet`) on each RGB frame to find each item's centre pixel, reads the depth there, and back-projects to `base_link` using the known camera pose. Detections are published on `/perception/<item>`.
4. **Orchestration:** `order_manager` processes each item: locate, open gripper, pre-grasp, linear approach, grasp, linear retreat, move to the bin, release, home. Failed steps are retried; a failed item is skipped and the arm returns home.

## Perception training

With the simulation running:

```bash
ros2 run retail_perception collect_data --ros-args -p count:=120   # auto-labelled frames in ~/dataset
~/venvs/perception/bin/python -m retail_perception.train_model     # writes ~/models/itemnet.pt
~/venvs/perception/bin/python -m retail_perception.evaluate_3d     # 3D error on the validation split
```

## Known limitations

- Item orientation is assumed upright and unrotated; only the position is measured.
- With the gripper attached, the cereal box is out of reach for the front grasp (its pre-grasp would put the wrist against the robot base).
- Under software rendering the simulation runs at about half real time.
