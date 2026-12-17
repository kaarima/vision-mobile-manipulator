# Tuning on the real robot

All values are in [`firmware/lib/core/config.h`](../firmware/lib/core/config.h). `[REPORT]` values come from our report. `[TUNE]` values are guesses to replace.

Put the robot on a stand, **wheels in the air**, then:

```bash
cd firmware
pio run -e calibrate -t upload && pio device monitor
```

| Step | Type | Change in `config.h` |
|---|---|---|
| 1. Motors | `l140`, then `r140` | Wrong wheel or no movement: the pins. Turns backwards: `LEFT_SIGN`, `RIGHT_SIGN` |
| 2. Steering centre | `s90`, `s85`... | `STEER_CENTRE` when the wheels are straight |
| 3. Steering direction | `s100` | Wheels must turn **right**. If not, `STEER_SIGN = -1` |
| 4. Steering limits | `s70`, `s110`... | `STEER_MIN`, `STEER_MAX`, just before the servo forces. The tool respects these limits too, so widen them step by step |
| 5. Elbow | `e170`, then go down by 10 | `ELBOW_UP`, `ELBOW_DOWN` |
| 6. Gripper | `g90`, `g80`... | `GRIPPER_OPEN`, `GRIPPER_CLOSED`. Holds the cube without buzzing |
| 7. Base joint | `b90`... | `BASE_HOLD` |
| 8. Camera | `p` | Teach the red cube in PixyMon first. Put the cube where the gripper closes: the `y` you read is `GRASP_Y` |
| 9. Distance | `p` | Measure with a ruler: `CAMERA_HEIGHT`, `CAMERA_TILT`, `CUBE_SIZE`, `FOREARM`. Find `ELBOW_LEVEL` with `e`: forearm horizontal. Move the cube 2 cm: `distance` must change by about 20 mm. Not ready yet? `ELBOW_ADJUST = 0` always uses `ELBOW_DOWN` |

Then flash the robot program and test on the floor:

| What you see | Try |
|---|---|
| Zigzags towards the cube | lower `KP`, or raise `KD` a little |
| Turns too late | raise `KP` |
| Stops too far or too close | `GRASP_Y` |
| Motors hum but do not turn | raise `PIVOT_PWM`, `FORWARD_PWM` |
| Never stops correcting before the grasp | raise `CENTRE_TOLERANCE`, or lower `PIVOT_PWM` |
| Often goes back to scanning | teach the colour again in the real light, or raise `LOST_FRAMES` |
