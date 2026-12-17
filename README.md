# Vision-guided mobile manipulator

A small robot car with a 3D-printed arm. It finds a red cube with its camera, drives to it and picks it up, with no remote control.

![The robot picks up the cube](media/robot_pick.gif)

Third-year team project at INSAT, Tunisia (2025-2026), by Karima Boussetta, Adem Mighri and Mouadh Elkhoualdi. Supervised by Dr. Boutheina Ben Abdelaziz.

> The original code was lost. The code here is a rewrite from December 2026, based on our project report. The video shows the robot running the original version. The rewrite is tested on a PC and in simulation, not yet on the robot.

## How it works

| | |
|---|---|
| ![The robot](media/robot.png) | **Teensy 4.1** runs everything <br> **Pixy2** camera finds the red cube (SPI) <br> **2 DC motors** with BTS7960 drivers on the rear wheels <br> **MG995** servo steers the front wheels <br> **3 MG90S** servos on a PCA9685 move the arm (I2C) <br> **LiPo 3S** for the car, separate **LiFePO4** pack for the arm |

The robot is always in one of six phases:

```mermaid
stateDiagram-v2
    direction LR
    [*] --> INIT
    INIT --> SCANNING
    SCANNING --> TRACKING: cube seen
    TRACKING --> STABILISING: cube close (y ≥ 160 px)
    STABILISING --> GRASPING: after 2 s
    GRASPING --> HALT
    TRACKING --> SCANNING: cube lost
    STABILISING --> SCANNING: cube lost
```

- **Scanning:** turns left and right until the camera sees red.
- **Tracking:** a PD controller steers to keep the cube in the middle of the image. `correction = 0.35 · error + 0.25 · change in error`
- **Stabilising:** stops, turns on the spot until the cube is centred, and measures its distance from its height in the image.
- **Grasping:** computes the elbow angle that reaches that distance (about 20°), lowers the elbow from 170°, closes the gripper, lifts. The elbow follows a cosine S-curve, so it starts and stops smoothly.

## What is in this repo

| Folder | Content |
|---|---|
| [`firmware/`](firmware) | Robot program for the Teensy, calibration tool, PC tests |
| [`simulation/`](simulation) | ROS 2 simulation: say "pick the red cube" and a TurtleBot3 does it |
| [`docs/`](docs) | [Wiring](docs/hardware.md), [tuning](docs/tuning.md), [design notes](docs/design.md) |

## Run the firmware

The logic is separate from the hardware, so it can be tested without the robot:

```bash
cd firmware
cmake -S test -B build && cmake --build build && ./build/tests
```

The last test closes the loop with a simple model of the car and camera. It places the cube at 21 positions and checks that the robot ends in front of it every time.

To flash the robot, with [PlatformIO](https://platformio.org):

```bash
git clone --depth 1 https://github.com/charmedlabs/pixy2 /tmp/pixy2
cp -r /tmp/pixy2/src/host/arduino/libraries/Pixy2 lib/
pio run -e calibrate -t upload    # first: see docs/tuning.md
pio run -e robot -t upload
```

**Calibrate before the first run.** The report does not give every pin and servo angle. Those values are marked `[TUNE]` in [`config.h`](firmware/lib/core/config.h).

## Simulation

![Simulation](media/simulation.gif)

The simulation explores what our small robot could not do: voice commands, maps and motion planning. It uses a **TurtleBot3 Waffle Pi with an OpenMANIPULATOR-X arm**, not a model of our robot.

```
voice (Whisper) → colour to pick → camera (OpenCV) → Nav2 → camera again → MoveIt 2 → cube lifted
```

It understands English and French: "Pick the blue cube", "Va chercher le cube rouge".

Result: 9 missions out of 9 ended with the cube lifted (three per colour, restarting the simulation each time, same cube positions). The microphone part was not tested in this version: the commands were sent as text.

Install and run: see [`simulation/README.md`](simulation/README.md).

## Limits

- Detection is by colour only. Any red object can fool the robot.
- The robot has no distance sensor: it estimates the distance from the cube's height in the image, assuming a flat floor and a known camera position.
- Only the elbow moves during the grasp. It can correct the distance by a few centimetres, not the height or the side. The car does the rest by aligning itself.
- In the simulation, a plugin holds the cube once the fingers are closed around it, because Gazebo Classic cannot hold small objects by friction.
