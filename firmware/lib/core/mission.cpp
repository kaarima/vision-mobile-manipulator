#include "mission.h"

#include <stdlib.h>

namespace {

float clampSteering(float angle) {
    if (angle < cfg::STEER_MIN) return cfg::STEER_MIN;
    if (angle > cfg::STEER_MAX) return cfg::STEER_MAX;
    return angle;
}

}  // namespace

const char* phaseName(Phase p) {
    switch (p) {
        case Phase::Init:        return "INIT";
        case Phase::Scanning:    return "SCANNING";
        case Phase::Tracking:    return "TRACKING";
        case Phase::Stabilising: return "STABILISING";
        case Phase::Grasping:    return "GRASPING";
        case Phase::Halt:        return "HALT";
    }
    return "?";
}

void Mission::enter(Phase p, uint32_t now) {
    phase_ = p;
    since_ = now;
    missed_ = 0;
    if (p == Phase::Tracking) pd_.reset();
    if (p != Phase::Tracking) steering_ = cfg::STEER_CENTRE;
    if (p == Phase::Grasping) grasp_.start(now, elbowFor(cubeY_));
}

// One missed frame is often only a reflection, so we wait for LOST_FRAMES.
bool Mission::cubeLost(const Vision& v) {
    if (!v.fresh) return false;
    missed_ = v.seen ? 0 : missed_ + 1;
    return missed_ >= cfg::LOST_FRAMES;
}

Command Mission::update(uint32_t now, const Vision& v) {
    if (!started_) {
        started_ = true;
        since_ = lastFrame_ = now;
    }
    if (v.fresh) lastFrame_ = now;
    const bool newCube = v.fresh && v.seen;
    if (newCube) {
        error_ = v.x - cfg::IMAGE_CENTRE_X;
        cubeY_ = phase_ == Phase::Stabilising ? 0.8f * cubeY_ + 0.2f * v.y : v.y;
    }

    // ------------------------------------------------ 1. choose the phase
    switch (phase_) {
        case Phase::Init:
            if (now - since_ >= cfg::START_DELAY_MS) enter(Phase::Scanning, now);
            break;
        case Phase::Scanning:
            if (newCube) enter(Phase::Tracking, now);
            break;
        case Phase::Tracking:
            if (cubeLost(v)) enter(Phase::Scanning, now);
            else if (newCube && v.y >= cfg::GRASP_Y) enter(Phase::Stabilising, now);
            break;
        case Phase::Stabilising:
            if (cubeLost(v)) enter(Phase::Scanning, now);
            else if (now - since_ >= cfg::STABILISE_MS) enter(Phase::Grasping, now);
            break;
        case Phase::Grasping:
            if (grasp_.done()) enter(Phase::Halt, now);
            break;
        case Phase::Halt:
            break;
    }

    // ------------------------------------------------ 2. act for that phase
    Command c{0, 0, cfg::STEER_CENTRE, grasp_.update(now)};
    int pivot = 0;  // +1 turns right, -1 turns left

    switch (phase_) {
        case Phase::Scanning:
            // Left, right, left... The first swing is half as long, otherwise the
            // robot would only ever look at the left side of where it started.
            pivot = ((now - since_ + cfg::PIVOT_SWITCH_MS / 2) / cfg::PIVOT_SWITCH_MS) % 2 ? 1 : -1;
            break;
        case Phase::Tracking:
            if (newCube)
                steering_ = clampSteering(cfg::STEER_CENTRE + cfg::STEER_SIGN * pd_.update(error_));
            c.steering = steering_;
            c.left = c.right = cfg::FORWARD_PWM;
            break;
        case Phase::Stabilising:
            if (abs(error_) > cfg::CENTRE_TOLERANCE) pivot = error_ > 0 ? 1 : -1;
            break;
        case Phase::Init:
        case Phase::Grasping:
        case Phase::Halt:
            break;
    }
    if (pivot != 0) {
        c.left = pivot * cfg::PIVOT_PWM;
        c.right = -pivot * cfg::PIVOT_PWM;
    }

    // ------------------------------------------------ 3. never drive blind
    if (now - lastFrame_ > cfg::CAMERA_TIMEOUT_MS) c.left = c.right = 0;
    return c;
}
