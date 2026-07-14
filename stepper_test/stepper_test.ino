#include <Arduino.h>
const int STEP_PIN = 4;
const int DIR_PIN  = 5;
const int ENA_PIN  = 21;   // changed from 6 (flash-reserved pin)
int frequency = 1000;      // start slower, lower later once confirmed working

void setup() {
  pinMode(DIR_PIN, OUTPUT);
  pinMode(ENA_PIN, OUTPUT);
  pinMode(STEP_PIN, OUTPUT);
  digitalWrite(DIR_PIN, HIGH);
  digitalWrite(ENA_PIN, LOW); // enable driver (A4988 active LOW)
}

void loop() {
  digitalWrite(STEP_PIN, HIGH);
  delayMicroseconds(frequency);
  digitalWrite(STEP_PIN, LOW);
  delayMicroseconds(frequency);
}
