// From the cube's height in the image to the elbow angle that reaches it.
//
// 1. The camera looks down at the floor, so the cube's y gives its distance.
// 2. Only the elbow moves. Its hand follows an arc: reach = FOREARM * cos(angle
//    below horizontal). We invert that to get the angle (one-joint IK).
//
// Everything is relative to one calibrated point: a cube at GRASP_Y is grasped
// with the elbow at ELBOW_DOWN. So the camera-to-arm distance is not needed.
#pragma once
#include <math.h>
#include "config.h"

// Distance on the floor between the camera and the cube, in metres.
inline float cubeDistance(float y) {
    const float below = cfg::CAMERA_TILT * float(M_PI) / 180 + atanf((y - cfg::IMAGE_CENTRE_Y) / cfg::FOCAL_PX);
    return (cfg::CAMERA_HEIGHT - cfg::CUBE_SIZE / 2) / tanf(below);
}

// Servo angle of the elbow, in degrees.
inline float elbowFor(float y) {
    const float rad = float(M_PI) / 180;
    const float extra = cubeDistance(y) - cubeDistance(cfg::GRASP_Y);  // + = cube further away
    float c = cosf((cfg::ELBOW_LEVEL - cfg::ELBOW_DOWN) * rad) + extra / cfg::FOREARM;
    c = fminf(1.0f, fmaxf(-1.0f, c));
    const float angle = cfg::ELBOW_LEVEL - acosf(c) / rad;
    // One joint cannot choose the height too, so only small corrections make sense.
    return fminf(cfg::ELBOW_DOWN + cfg::ELBOW_ADJUST, fmaxf(cfg::ELBOW_DOWN - cfg::ELBOW_ADJUST, angle));
}
