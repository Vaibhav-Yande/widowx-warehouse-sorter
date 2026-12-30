# WidowX Multi-Arm Sorting Line: ROS 2 Jazzy + Gazebo Harmonic

Three WidowX 250s robot arms sort coloured objects from a **moving conveyor belt** into matching bins, inside a simulated warehouse with safety fencing, walkways and signs. Each arm uses its own wrist camera to find its colour, follows the object while the belt keeps running, picks it up and places it in the bin.

![Three arms sorting from the moving belt](docs/images/sorting.gif)

*Animation sped up about 5 times.*

## Features

- **Picking from a running belt:** the wrist RGB-D camera measures each object's position and speed, and the arm moves with the object while the gripper closes. The belt never stops.
- **Continuous sorting:** 15 objects in a random order, with random gaps and positions, sorted by three arms working independently.
- **Three modes:** fixed belt, moving belt with 3 objects, and moving belt with random objects.
- **Warehouse environment:** fenced robot cell, conveyor guards, walkways, exits, pallet racking and safety signs, generated to fit the belt length.
- **ros2_control:** joint trajectory and gripper action controllers for every arm.

| Colour | Object | Arm |
|---|---|---|
| Blue | Plastic | `arm1` |
| Red | Metal | `arm2` |
| Green | Paper | `arm3` |

## Gallery

### Warehouse overview
![Warehouse overview](docs/images/overview.png)

### Robot cell
![Robot cell with three arms](docs/images/cell.png)

### Placing an object while the belt runs
![Arm placing a red object in its bin](docs/images/placing.png)

### Conveyor infeed with guardrails
![Conveyor infeed](docs/images/infeed.png)

### Safety fence and access gate
![Safety fence and gate](docs/images/gate.png)

### Pallet racking
![Pallet racking](docs/images/racking.png)

### Emergency exit and fire extinguisher
![Emergency exit](docs/images/exit.png)

## Requirements

- Ubuntu 24.04 (developed on WSL2)
- ROS 2 Jazzy
- Gazebo Harmonic
- `interbotix_xsarm_descriptions` from Interbotix, for the arm model

## Installation

```bash
sudo apt install ros-jazzy-ros-gz ros-jazzy-gz-ros2-control ros-jazzy-ros2-control ros-jazzy-ros2-controllers ros-jazzy-xacro ros-jazzy-cv-bridge python3-opencv python3-numpy

mkdir -p ~/widowx_ws/src && cd ~/widowx_ws/src
git clone -b jazzy https://github.com/Interbotix/interbotix_ros_manipulators.git
git clone https://github.com/Vaibhav-Yande/widowx-warehouse-sorter.git widowx_gz_sim

cd ~/widowx_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select interbotix_xsarm_descriptions widowx_gz_sim
```

## Usage

**Terminal 1:** start the simulation.

```bash
source ~/widowx_ws/install/setup.bash
ros2 launch widowx_gz_sim sim_3_widowx.launch.py random_objects:=15
```

**Terminal 2:** once all controllers report "Configured and activated", start sorting.

```bash
source ~/widowx_ws/install/setup.bash
python3 ~/widowx_ws/src/widowx_gz_sim/scripts/continuous_sorter.py
```

Restart Terminal 1 before each new pass.

### Modes

| Mode | Launch argument | Script |
|---|---|---|
| Random objects, moving belt | `random_objects:=15` | `continuous_sorter.py` |
| 3 objects, moving belt | `moving_belt:=true` | `moving_sorter.py` |
| 3 objects, fixed belt | none | `vision_sorter.py` |

### Options

| Option | Where | Meaning |
|---|---|---|
| `seed:=1254` | launch | Repeat the same random mix |
| `warehouse:=false` | launch | Leave out the warehouse (lighter to draw) |
| `gpu:=true` | launch | Draw on the graphics chip. Off by default: on the WSL2 development laptop it led to driver crashes and system freezes |
| `--speed 0.05` | moving-belt scripts | Belt speed in m/s, 0.03 to 0.06 (default 0.06) |

## How it works

1. The belt carries the objects past the arms, and each arm watches for its own colour.
2. The wrist camera image is filtered by colour, and the depth image gives the object's position. Several frames give its speed.
3. The arm comes down where the object will be and moves with it while the gripper closes.
4. If the object is centred between the fingers, a Gazebo `DetachableJoint` holds it. If not, the arm doesn't attach it.
5. The arm lifts the object, places it in the bin and goes back to watching the belt.

## Results

In a headless test inside the warehouse (`seed:=1254`, belt at 6 cm/s), **15 of 15 objects** ended up in the right bins, with the simulation running at real-time speed.

## Safety layout

| Item | In the model | Guideline |
|---|---|---|
| Perimeter fence | 2.0 m high | ISO 10218-2:2011: at least 1.4 m |
| Walkways | 1.2 m wide | OSHA 1910.36: at least 0.71 m |
| Exits | Two, 1.1 m wide, signed | OSHA 1910.36, 1910.37 |
| Fire extinguishers | Handle at 1.2 m | OSHA guidance: 3.5 to 5 ft |
| Belt tunnel | 0.85 m long, 10.5 cm opening | Based on ISO 13857 * |
| Conveyor guardrails | 1.07 m high | Based on OSHA 1910.29 * |
| Electrical panel clearance | 0.92 m | Based on OSHA 1910.303 * |

\* Not checked against the text of the standard.

> **This is a visual model, not a certified safety design.** The emergency stop buttons, gate and status light are scenery and don't stop the robots.

## Project structure

```
widowx_gz_sim/
├── config/    controller settings
├── docs/      images for this README
├── launch/    sim_3_widowx.launch.py (main launch), warehouse.py (builds the warehouse)
├── media/     warehouse signs
├── scripts/   vision_sorter.py, moving_sorter.py, continuous_sorter.py
├── urdf/      WidowX 250s with wrist camera and attach joints
└── worlds/    fixed-belt and moving-belt worlds
```

## Known limitations

- Gazebo reports a `mimic constraint` error for `right_finger` at startup. The physics engine doesn't support that link between the fingers; the attach joint holds the object instead.
- The belt is one plain colour, so you see the objects travel but not the belt surface.

## Future goals

- [ ] **Working safety system:** make the emergency stop buttons and gate switch actually stop the arms and belt, and add a light curtain at the belt entrance.
- [ ] **AI object detection:** replace colour filtering with a trained model that recognises real waste such as bottles, cans and paper.
- [ ] **More realistic objects:** varied shapes, sizes and weights, including objects that touch or overlap.
- [ ] **Friction-based grasping:** hold objects with the gripper alone, without the simulated attach joint.
- [ ] **Motion planning with MoveIt 2:** plan paths that avoid collisions instead of using set poses.
- [ ] **Shared work between arms:** let a free arm pick an object that another arm missed.
- [ ] **Faster belt:** sort reliably above the current 6 cm/s limit.
- [ ] **Endless sorting:** keep feeding new objects without restarting the simulation.
- [ ] **Live dashboard:** show sorted counts, misses and arm status.
- [ ] **Real robot test:** run the sorter on physical WidowX 250s arms.

## Credits

The WidowX 250s model comes from [Interbotix / Trossen Robotics](https://github.com/Interbotix/interbotix_ros_manipulators).
