// Thin layer over the real parts. No decisions are taken here.
#pragma once
#include "mission.h"

namespace hw {

void stopMotorsAtBoot();            // call first in setup()
bool beginCamera();
bool beginArm();
void beginSteering();

Vision readCamera();                // never waits for a frame
void setMotors(int left, int right);
void setSteering(float degrees);
void setArm(const ArmPose& pose);

}  // namespace hw
