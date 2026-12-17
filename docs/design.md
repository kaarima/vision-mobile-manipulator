# Design notes

## Firmware

```
camera ──> Mission::update() ──> motors, steering, arm
           (no hardware code)
```

`Mission` gets the time and what the camera sees, and returns what every motor should do. `hardware.cpp` only translates. This is why the same code runs on the Teensy and in the PC tests.

Nothing in the loop waits. The arm sequence is a small state machine that gives the angle for the current time, so the robot can always react.

**PD.** `error = cube x − 158`, in pixels. The result is in degrees, added to the steering centre. The derivative is the change since the last camera frame, not divided by time, as in the original. So `KD` depends on the camera's frame rate, and the controller only runs when a new frame arrives.

**Distance to elbow angle.** The shoulder is fixed, so only the elbow reaches for the cube. The camera's height and tilt turn the cube's `y` into a distance. The hand moves on a circle, `reach = L · cos(angle)`, so `angle = acos(reach / L)`: inverse kinematics for one joint. It is computed relative to one calibrated point (`GRASP_Y` ↔ `ELBOW_DOWN`), and the correction is limited to 15°, because one joint cannot also choose the height.

**S-curve.** `θ(t) = θ₀ + (θ₁ − θ₀)(1 − cos(πt/T))/2`. The speed is zero at both ends. Going from 170° to 20° in 1.5 s, the peak speed is (π/2) · 150/1.5 = 157°/s, halfway.

## What changed from the report

| Report | Here | Why |
|---|---|---|
| Scans 2 s left, 2 s right | The first swing lasts 1 s | Otherwise the robot only ever looks at the left side of its starting direction. The closed-loop test showed it: a cube 60° to the right was never found |
| Text describes a fixed grasp, elbow at 20° | The elbow angle is computed from the distance, 20° is the reference | How the team aligned and grasped on the robot |
| One frame without the cube = lost | Three frames | One missed frame is often a reflection |
| Nothing about a camera failure | Motors stop after 250 ms without a frame | The robot must not drive blind |
| Text says the PCA9685 drives the steering | Direct PWM on pin 15 | The report's diagrams both show pin 15 |
| Text says `158 − x`, diagrams say `x − 158` | `x − 158` | Same thing once `STEER_SIGN` is set |

## Simulation

- **Where is the cube?** The node follows the pixel's ray down to the floor. From 0.33 to 0.55 m the error was 12 mm or less. It grows with distance, so the robot measures again on the way.
- **Why two steps to reach it?** Nav2 avoids obstacles but stops within about 25 cm, which is not enough for a grasp. The camera guides the last half metre.
- **Why drive the last 10 cm from memory?** The arm reaches the floor only up to about 25 cm ahead, and the camera cannot see a cube that close. The robot remembers the cube's position in the odometry frame.
- **How does it know it holds the cube?** The fingers do not stall in Gazebo, so their position proves nothing. The camera must see a big blob of the right colour above the horizon. A grasp aimed 3 cm off is correctly reported as failed.
