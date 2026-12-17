// The robot's state machine (report, figure III.5):
//
//   INIT -> SCANNING -> TRACKING -> STABILISING -> GRASPING -> HALT
//              ^            |             |
//              +------------+-------------+   cube lost
//
// No hardware code here. It takes what the camera sees and returns what the
// motors and the arm should do, so the same code runs in the PC tests.
#pragma once
#include <stdint.h>
#include "config.h"
#include "grasp.h"
#include "pd.h"
#include "reach.h"

enum class Phase { Init, Scanning, Tracking, Stabilising, Grasping, Halt };

struct Vision {
    bool fresh;  // a new camera frame arrived since the last call
    bool seen;   // the red cube is in that frame
    int x, y;    // its centre, in pixels (y grows downwards)
};

struct Command {
    int left, right;  // rear motors, PWM -255..255, positive = forward
    float steering;   // degrees
    ArmPose arm;
};

class Mission {
public:
    Command update(uint32_t now, const Vision& v);
    Phase phase() const { return phase_; }
    float cubeY() const { return cubeY_; }

private:
    Phase phase_ = Phase::Init;
    uint32_t since_ = 0;        // when the current phase started
    uint32_t lastFrame_ = 0;    // when the camera last answered
    int missed_ = 0;            // frames in a row without the cube
    int error_ = 0;             // pixels, positive = cube on the right
    float cubeY_ = cfg::GRASP_Y;  // smoothed while stabilising, gives the distance
    float steering_ = cfg::STEER_CENTRE;
    bool started_ = false;
    Pd pd_{cfg::KP, cfg::KD};
    GraspSequence grasp_;

    void enter(Phase p, uint32_t now);
    bool cubeLost(const Vision& v);
};

const char* phaseName(Phase p);
