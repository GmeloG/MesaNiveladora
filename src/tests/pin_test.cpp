// Teste de pinos dos servos SEM PWM: D9 (PD15) e D10 (PD14) alternam
// entre 3,3 V e 0 V a cada segundo. Medir com o multímetro contra GND.
// O LD1 verde acompanha o estado dos pinos.
#include <Arduino.h>
#include "pins.h"

void setup() {
  pinMode(SERVO_ROLL_PIN, OUTPUT);
  pinMode(SERVO_PITCH_PIN, OUTPUT);
  pinMode(LED_BUILTIN, OUTPUT);
}

void loop() {
  static bool on = false;
  on = !on;
  digitalWrite(SERVO_ROLL_PIN,  on ? HIGH : LOW);
  digitalWrite(SERVO_PITCH_PIN, on ? HIGH : LOW);
  digitalWrite(LED_BUILTIN,     on ? HIGH : LOW);
  delay(1000);
}
