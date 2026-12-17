// The grasp sequence: open, elbow down, close, elbow up.
// It never blocks: update() is called every loop and returns the angles to send.
#pragma once
#include "config.h"
#include "scurve.h"

struct ArmPose {
    float base, elbow, gripper;
};

class GraspSequence {
public:
    enum class Step { Idle, Open, Lower, Close, Lift, Done };

    // elbowDown: computed from the cube's distance, see reach.h
    void start(uint32_t now, float elbowDown) {
        down_ = elbowDown;
        enter(Step::Open, now);
    }
    bool done() const { return step_ == Step::Done; }
    Step step() const { return step_; }

    ArmPose update(uint32_t now) {
        const uint32_t t = now - since_;
        switch (step_) {
            case Step::Open:  if (t >= cfg::GRIPPER_MS)    enter(Step::Lower, now); break;
            case Step::Lower: if (t >= cfg::ELBOW_MOVE_MS) enter(Step::Close, now); break;
            case Step::Close: if (t >= cfg::GRIPPER_MS)    enter(Step::Lift, now);  break;
            case Step::Lift:  if (t >= cfg::ELBOW_MOVE_MS) enter(Step::Done, now);  break;
            case Step::Idle:
            case Step::Done:  break;
        }
        return pose(now - since_);
    }

private:
    Step step_ = Step::Idle;
    uint32_t since_ = 0;
    float down_ = cfg::ELBOW_DOWN;

    void enter(Step s, uint32_t now) { step_ = s; since_ = now; }

    ArmPose pose(uint32_t t) const {
        using namespace cfg;
        switch (step_) {
            case Step::Lower: return {BASE_HOLD, sCurve(ELBOW_UP, down_, t, ELBOW_MOVE_MS), GRIPPER_OPEN};
            case Step::Close: return {BASE_HOLD, down_, GRIPPER_CLOSED};
            case Step::Lift:  return {BASE_HOLD, sCurve(down_, ELBOW_UP, t, ELBOW_MOVE_MS), GRIPPER_CLOSED};
            case Step::Done:  return {BASE_HOLD, ELBOW_UP, GRIPPER_CLOSED};
            case Step::Idle:
            case Step::Open:  break;
        }
        return {BASE_HOLD, ELBOW_UP, GRIPPER_OPEN};
    }
};
