// Calibration tool. Put the robot on a stand with the wheels in the air.
// Type a letter and a number in the serial monitor, then Enter:
//   s90   steering angle          b90   arm base angle
//   e170  elbow angle             g90   gripper angle
//   l140  left motor for 0.5 s    r140  right motor for 0.5 s   (negative = reverse)
//   p     show / hide what the camera sees
#include <Arduino.h>

#include "hardware.h"

static ArmPose arm{cfg::BASE_HOLD, cfg::ELBOW_UP, cfg::GRIPPER_OPEN};
static bool showCamera = false;

static void pulseMotors(int left, int right) {
    hw::setMotors(left, right);
    delay(500);
    hw::setMotors(0, 0);
}

static void run(char command, int value) {
    switch (command) {
        case 's': hw::setSteering(value); break;
        case 'b': arm.base = value;    hw::setArm(arm); break;
        case 'e': arm.elbow = value;   hw::setArm(arm); break;
        case 'g': arm.gripper = value; hw::setArm(arm); break;
        case 'l': pulseMotors(value, 0); break;
        case 'r': pulseMotors(0, value); break;
        case 'p': showCamera = !showCamera; break;
        default:  Serial.println("? commands: s b e g l r + number, or p"); return;
    }
    Serial.printf("ok %c %d\n", command, value);
}

void setup() {
    hw::stopMotorsAtBoot();
    Serial.begin(115200);
    while (!Serial && millis() < 4000) {}
    hw::beginSteering();
    Serial.println(hw::beginArm() ? "PCA9685 ok" : "PCA9685 NOT FOUND");
    Serial.println(hw::beginCamera() ? "Pixy2 ok" : "Pixy2 NOT FOUND");
}

void loop() {
    if (Serial.available()) {
        String line = Serial.readStringUntil('\n');
        line.trim();
        if (line.length() > 0) run(line[0], line.substring(1).toInt());
    }
    if (showCamera) {
        const Vision v = hw::readCamera();
        if (v.fresh && v.seen) Serial.printf("x=%d y=%d distance=%.0f mm elbow=%.0f\n", v.x, v.y,
                                             1000 * cubeDistance(v.y), elbowFor(v.y));
        else if (v.fresh) Serial.println("no cube");
        delay(100);
    }
}
