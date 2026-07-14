/*
 * ============================================================
 *  PROJECT   : ESP32 Stepper Motor Control - A4988 Driver
 *  ROLE      : STEPPER MOTOR TEST (CW / CCW ROTATION)
 *  VERSION   : STEP_TEST_0.02 (added direction toggle, full-step mode)
 *  DATE      :
 * ============================================================
 *  DESCRIPTION:
 *  Drives a bipolar stepper motor (e.g. 17HS8401S, 6-wire type
 *  wired as 4-wire bipolar) using an A4988 stepper driver
 *  controlled from an ESP32 dev board.
 *
 *  The motor completes one full revolution (200 steps, full-step
 *  mode) in the clockwise direction, pauses briefly, then
 *  completes one full revolution counter-clockwise, and repeats
 *  this cycle continuously in loop().
 *
 *  WIRING:
 *    STEP_PIN (GPIO4)  -> A4988 STEP
 *    DIR_PIN  (GPIO5)  -> A4988 DIR
 *    ENA_PIN  (GPIO21) -> A4988 ENABLE   (active LOW = enabled)
 *    A4988 VDD         -> ESP32 3.3V
 *    A4988 GND (logic) -> ESP32 GND
 *    A4988 VMOT/GND    -> external 8-35V motor power supply
 *    A4988 1A/1B, 2A/2B-> motor coil pairs
 *
 *  NOTES:
 *    - GPIO6-11 avoided (reserved for onboard SPI flash)
 *    - MS1/MS2/MS3 left floating -> full-step mode (200 steps/rev)
 *    - Vref (current limit) must be set via trimpot BEFORE
 *      connecting the motor, matched to motor's rated current
 * ============================================================
 */

#include <Arduino.h>

const int STEP_PIN = 4;
const int DIR_PIN  = 5;
const int ENA_PIN  = 21;   // changed from 6 (flash-reserved pin)

int frequency = 1000;        // step pulse delay in microseconds; lower = faster
const int stepsPerRev = 200; // full step, 1.8 deg/step motor

void setup() {
  pinMode(DIR_PIN, OUTPUT);
  pinMode(ENA_PIN, OUTPUT);
  pinMode(STEP_PIN, OUTPUT);

  digitalWrite(ENA_PIN, LOW); // enable driver (A4988 active LOW)
}

void loop() {
  // Clockwise - 1 full revolution
  digitalWrite(DIR_PIN, HIGH);
  for (int i = 0; i < stepsPerRev; i++) {
    digitalWrite(STEP_PIN, HIGH);
    delayMicroseconds(frequency);
    digitalWrite(STEP_PIN, LOW);
    delayMicroseconds(frequency);
  }

  delay(1000); // pause between direction changes

  // Counter-clockwise - 1 full revolution
  digitalWrite(DIR_PIN, LOW);
  for (int i = 0; i < stepsPerRev; i++) {
    digitalWrite(STEP_PIN, HIGH);
    delayMicroseconds(frequency);
    digitalWrite(STEP_PIN, LOW);
    delayMicroseconds(frequency);
  }

  delay(1000); // pause between direction changes
}
