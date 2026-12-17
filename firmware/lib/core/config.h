// Every number of the robot lives here.
//   [REPORT] value written in our project report
//   [TUNE]   not in the report: a safe starting value, to be measured on the robot
//            (see docs/tuning.md)
#pragma once
#include <stdint.h>

namespace cfg {

// ---------------------------------------------------------------- Pins
constexpr int PIN_STEERING = 15;     // [REPORT] MG995, direct PWM from the Teensy
// Pixy2:   SPI on 11 (MOSI), 12 (MISO), 13 (SCK)    [REPORT: SPI]
// PCA9685: I2C on 18 (SDA), 19 (SCL)                [REPORT: I2C]
constexpr int PIN_LEFT_RPWM  = 2;    // [TUNE] BTS7960 #1, forward
constexpr int PIN_LEFT_LPWM  = 3;    // [TUNE] BTS7960 #1, reverse
constexpr int PIN_RIGHT_RPWM = 4;    // [TUNE] BTS7960 #2, forward
constexpr int PIN_RIGHT_LPWM = 5;    // [TUNE] BTS7960 #2, reverse

// ---------------------------------------------------------------- Camera
constexpr int     IMAGE_CENTRE_X = 158;   // [REPORT] 316 px wide image
constexpr float   IMAGE_CENTRE_Y = 104;   // 208 px high image
constexpr float   FOCAL_PX       = 274;   // from the Pixy2's 60 degree view
constexpr float   CAMERA_HEIGHT  = 0.25f; // [TUNE] metres above the floor
constexpr float   CAMERA_TILT    = 25.0f; // [TUNE] degrees below horizontal
constexpr float   CUBE_SIZE      = 0.04f; // [TUNE] metres
constexpr uint8_t RED_SIGNATURE  = 1;     // [TUNE] signature slot taught in PixyMon
constexpr int     GRASP_Y        = 160;   // [REPORT] cube this low in the image = close enough
constexpr int     LOST_FRAMES    = 3;     // [TUNE] missed frames before we say "lost" (1 = original)
constexpr uint32_t CAMERA_TIMEOUT_MS = 250;  // [TUNE] no camera data for this long = stop

// ---------------------------------------------------------------- Steering (PD)
constexpr float KP = 0.35f;               // [REPORT] degrees per pixel
constexpr float KD = 0.25f;               // [REPORT] degrees per pixel of change per frame
constexpr float STEER_CENTRE = 90.0f;     // [TUNE] wheels straight
constexpr float STEER_MIN    = 60.0f;     // [TUNE] mechanical limit
constexpr float STEER_MAX    = 120.0f;    // [TUNE] mechanical limit
constexpr float STEER_SIGN   = 1.0f;      // [TUNE] -1 if the wheels turn the wrong way

// ---------------------------------------------------------------- Drive (PWM 0-255)
constexpr int PIVOT_PWM   = 140;          // [REPORT] strong enough not to stall
constexpr int FORWARD_PWM = 140;          // [TUNE]
constexpr uint32_t PIVOT_SWITCH_MS = 2000;  // [REPORT] left 2 s, right 2 s, ...
constexpr int LEFT_SIGN  = 1;             // [TUNE] -1 if this motor runs backwards
constexpr int RIGHT_SIGN = 1;             // [TUNE]

// ---------------------------------------------------------------- Mission timing
constexpr uint32_t START_DELAY_MS   = 2000;  // [TUNE] time to take your hands away
constexpr uint32_t STABILISE_MS     = 2000;  // [REPORT]
constexpr int      CENTRE_TOLERANCE = 15;    // [TUNE] pixels

// ---------------------------------------------------------------- Arm (degrees)
constexpr uint8_t CH_BASE = 0, CH_ELBOW = 1, CH_GRIPPER = 2;  // [TUNE] PCA9685 channels
constexpr float ELBOW_UP   = 170.0f;      // [REPORT]
constexpr float ELBOW_DOWN = 20.0f;       // [REPORT] for a cube exactly at GRASP_Y
constexpr float ELBOW_LEVEL  = 60.0f;     // [TUNE] servo angle when the forearm is horizontal
constexpr float ELBOW_ADJUST = 15.0f;     // [TUNE] biggest correction from the distance (0 = always ELBOW_DOWN)
constexpr float FOREARM      = 0.12f;     // [TUNE] metres, elbow axis to between the fingers
constexpr uint32_t ELBOW_MOVE_MS = 1500;  // [REPORT] duration of the S-curve
constexpr float BASE_HOLD      = 90.0f;   // [TUNE] this joint never moves
constexpr float GRIPPER_OPEN   = 90.0f;   // [TUNE]
constexpr float GRIPPER_CLOSED = 30.0f;   // [TUNE] just tight enough: an MG90S that stalls overheats
constexpr uint32_t GRIPPER_MS  = 500;     // [TUNE] time for the fingers to move
constexpr int SERVO_US_0   = 500;         // [TUNE] MG90S pulse at 0 degrees
constexpr int SERVO_US_180 = 2400;        // [TUNE] MG90S pulse at 180 degrees

}  // namespace cfg
