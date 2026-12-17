// Find the red cube, drive to it, pick it up.
#include <Arduino.h>

#include "hardware.h"
#include "mission.h"

static Mission mission;

static void stopForever(const char* reason) {
    hw::setMotors(0, 0);
    while (true) {
        Serial.println(reason);
        delay(1000);
    }
}

void setup() {
    hw::stopMotorsAtBoot();
    Serial.begin(115200);
    hw::beginSteering();
    if (!hw::beginArm()) stopForever("PCA9685 not found: check I2C (18, 19) and its power");
    hw::setArm({cfg::BASE_HOLD, cfg::ELBOW_UP, cfg::GRIPPER_OPEN});
    if (!hw::beginCamera()) stopForever("Pixy2 not found: check SPI and PixyMon interface setting");
}

void loop() {
    static Phase lastPhase = Phase::Init;
    static uint32_t lastArm = 0;

    const uint32_t now = millis();
    const Vision v = hw::readCamera();
    const Command c = mission.update(now, v);

    hw::setMotors(c.left, c.right);
    hw::setSteering(c.steering);
    if (now - lastArm >= 20) {  // servos only listen 50 times per second
        lastArm = now;
        hw::setArm(c.arm);
    }

    if (mission.phase() != lastPhase) {
        lastPhase = mission.phase();
        Serial.printf("%lu ms  %s\n", (unsigned long)now, phaseName(lastPhase));
        if (lastPhase == Phase::Grasping)
            Serial.printf("cube at %.0f mm, elbow to %.0f deg\n", 1000 * cubeDistance(mission.cubeY()),
                          elbowFor(mission.cubeY()));
    }
    if (v.fresh && v.seen && mission.phase() == Phase::Tracking)
        Serial.printf("x=%d y=%d steering=%.1f\n", v.x, v.y, c.steering);
}
