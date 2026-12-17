#include "hardware.h"

#include <Adafruit_PWMServoDriver.h>
#include <Arduino.h>
#include <PWMServo.h>
#include <Pixy2.h>
#include <Wire.h>

namespace {

Pixy2 pixy;
Adafruit_PWMServoDriver pca;        // default I2C address 0x40
PWMServo steering;                  // hardware PWM, as in the report

// A BTS7960 has one input per direction. Only one of them may be active.
void setMotor(int forwardPin, int reversePin, int pwm) {
    pwm = constrain(pwm, -255, 255);
    if (pwm >= 0) {
        analogWrite(reversePin, 0);
        analogWrite(forwardPin, pwm);
    } else {
        analogWrite(forwardPin, 0);
        analogWrite(reversePin, -pwm);
    }
}

void setServo(uint8_t channel, float degrees) {
    const float ratio = constrain(degrees, 0.0f, 180.0f) / 180.0f;
    pca.writeMicroseconds(channel, cfg::SERVO_US_0 + ratio * (cfg::SERVO_US_180 - cfg::SERVO_US_0));
}

}  // namespace

namespace hw {

void stopMotorsAtBoot() {
    for (int pin : {cfg::PIN_LEFT_RPWM, cfg::PIN_LEFT_LPWM, cfg::PIN_RIGHT_RPWM, cfg::PIN_RIGHT_LPWM}) {
        pinMode(pin, OUTPUT);
        digitalWrite(pin, LOW);
    }
}

bool beginCamera() { return pixy.init() >= 0; }

bool beginArm() {
    Wire.begin();
    Wire.beginTransmission(0x40);
    if (Wire.endTransmission() != 0) return false;  // PCA9685 not answering
    pca.begin();
    pca.setPWMFreq(50);
    return true;
}

void beginSteering() {
    steering.attach(cfg::PIN_STEERING);
    setSteering(cfg::STEER_CENTRE);
}

Vision readCamera() {
    const int8_t n = pixy.ccc.getBlocks(false, 1 << (cfg::RED_SIGNATURE - 1));
    if (n < 0) return {false, false, 0, 0};  // busy or error: no new frame
    if (n == 0) return {true, false, 0, 0};
    const Block& biggest = pixy.ccc.blocks[0];  // Pixy2 sorts by area, largest first
    return {true, true, biggest.m_x, biggest.m_y};
}

void setMotors(int left, int right) {
    setMotor(cfg::PIN_LEFT_RPWM, cfg::PIN_LEFT_LPWM, cfg::LEFT_SIGN * left);
    setMotor(cfg::PIN_RIGHT_RPWM, cfg::PIN_RIGHT_LPWM, cfg::RIGHT_SIGN * right);
}

void setSteering(float degrees) {
    steering.write(int(constrain(degrees, cfg::STEER_MIN, cfg::STEER_MAX) + 0.5f));
}

void setArm(const ArmPose& pose) {
    setServo(cfg::CH_BASE, pose.base);
    setServo(cfg::CH_ELBOW, pose.elbow);
    setServo(cfg::CH_GRIPPER, pose.gripper);
}

}  // namespace hw
