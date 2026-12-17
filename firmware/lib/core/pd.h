// PD controller, same form as in the report:
//   correction = Kp * error + Kd * (error - previous error)
// The derivative is "per camera frame" and is not divided by dt, so Kd
// depends on the frame rate. Call update() once per new frame only.
#pragma once

class Pd {
public:
    Pd(float kp, float kd) : kp_(kp), kd_(kd) {}

    void reset() { hasPrevious_ = false; }

    float update(float error) {
        // First frame: no previous error, so no derivative kick.
        const float derivative = hasPrevious_ ? error - previous_ : 0.0f;
        previous_ = error;
        hasPrevious_ = true;
        return kp_ * error + kd_ * derivative;
    }

private:
    float kp_, kd_;
    float previous_ = 0.0f;
    bool hasPrevious_ = false;
};
