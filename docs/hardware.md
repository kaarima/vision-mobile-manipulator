# Wiring

![Arm design](../media/arm_cad.png)

| Part | Connected to | Source |
|---|---|---|
| Pixy2 | SPI: 11 (MOSI), 12 (MISO), 13 (SCK) | report: SPI |
| PCA9685 | I2C: 18 (SDA), 19 (SCL) | report: I2C |
| MG995 steering servo | pin 15, direct PWM | report |
| BTS7960 #1, left motor | pins 2 (RPWM), 3 (LPWM) | **to check on the robot** |
| BTS7960 #2, right motor | pins 4 (RPWM), 5 (LPWM) | **to check on the robot** |
| Arm servos: base, elbow, gripper | PCA9685 channels 0, 1, 2 | **to check on the robot** |

## Power

| Source | Feeds |
|---|---|
| LiPo 3S (12 V) | both BTS7960 |
| LiPo → 5 V converter | Teensy, Pixy2 |
| LiPo → 6 V converter | MG995 steering servo |
| LiFePO4 pack (2 × 3.2 V) | the three arm servos |

Two packs keep the arm's current peaks away from the Teensy and the camera. All grounds must be connected together.

## Check before powering on

- **Teensy 4.1 pins only accept 3.3 V.** Check that nothing sends 5 V back to it, including the BTS7960 current-sense pins.
- **Arm voltage.** Two full LiFePO4 cells give about 7.2 V. MG90S servos are usually rated for 4.8 to 6 V.
- **Pixy2 interface.** In PixyMon, set the data output to "Arduino ICSP SPI".
- **BTS7960 enable pins** (R_EN, L_EN) must be high, or the motors do not move.
