# Simulation

ROS 2 Humble, Gazebo Classic 11, Nav2, MoveIt 2.

## Install

With ROS 2 Humble on Ubuntu 22.04:

```bash
sudo apt install ros-humble-gazebo-ros-pkgs ros-humble-gazebo-ros2-control \
  ros-humble-ros2-controllers ros-humble-navigation2 ros-humble-nav2-bringup \
  ros-humble-slam-toolbox ros-humble-moveit ros-humble-turtlebot3-gazebo \
  ros-humble-turtlebot3-msgs ros-humble-cv-bridge ros-humble-tf2-geometry-msgs ros-humble-xacro

mkdir -p ~/ws/src && cd ~/ws/src
git clone -b humble https://github.com/ROBOTIS-GIT/turtlebot3_manipulation
git clone -b humble https://github.com/ROBOTIS-GIT/turtlebot3_simulations
git clone <this repo>
touch turtlebot3_manipulation/turtlebot3_manipulation_{hardware,teleop}/COLCON_IGNORE

cd ~/ws && colcon build && source install/setup.bash
```

For the microphone: `pip install openai-whisper sounddevice`

## Run

```bash
ros2 launch turtlebot3_voice_manipulation simulation.launch.py
```

Wait for `IDLE -> LISTENING`. Then, in a second terminal:

```bash
ros2 run turtlebot3_voice_manipulation say "Va chercher le cube rouge"
```

Options: `voice:=true` listens to the microphone, `gui:=false` hides Gazebo.
`ros2 topic echo /mission_state` shows the current step.

## Nodes

| Node | Job |
|---|---|
| `whisper_node` | microphone → `/voice_command` |
| `command_parser_node` | sentence → `/pick_target` (a colour) |
| `mission_manager_node` | state machine, sends the orders |
| `object_detection_node` | camera → `/detected_object` (position on the floor) |
| `navigation_node` | search, Nav2, then camera-guided approach |
| `manipulation_node` | MoveIt 2 arm movements and gripper |

`parsing.py`, `vision.py`, `arm_ik.py` and `mission.py` hold the logic and do not need ROS:

```bash
python3 -m pytest turtlebot3_voice_manipulation/test
```

`gazebo_grasp_fix` is a small Gazebo plugin. It fastens the cube to the hand when the closed fingers are really around it, and lets go when they open.
