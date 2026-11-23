#include "ServoArm.h"
#include "config.h"

// D5 = OC3A tren Mega 2560 (chan phan cung cua Timer3).
static_assert(SERVO_PIN == 5, "Servo dung OC3A (Timer3) -> chi dung duoc chan D5");

static uint16_t curUs = 0;

void servoWriteUs(uint16_t us) {
  if (us < 500)  us = 500;
  if (us > 2500) us = 2500;
  curUs = us;
  OCR3A = (uint16_t)(us * 2);          // Moi nhip = 0.5 us (16 MHz / 8)
}

uint16_t servoGetUs() { return curUs; }

void servoInit() {
  pinMode(SERVO_PIN, OUTPUT);
  // Timer3: Fast PWM, TOP = ICR3 (mode 14), chia 8 -> 0.5 us / nhip, 40000 nhip = 20 ms (50 Hz)
  TCCR3A = _BV(COM3A1) | _BV(WGM31);
  TCCR3B = _BV(WGM33) | _BV(WGM32) | _BV(CS31);
  ICR3 = 39999;
  servoWriteUs(SERVO_PULSE_RUN);
}

void servoTest() {
  Serial.print(F("[SERVO] D5: len "));
  Serial.print(SERVO_PULSE_OBST);
  Serial.println(F(" us"));
  servoWriteUs(SERVO_PULSE_OBST);
  delay(1000);
  Serial.print(F("[SERVO] ve "));
  Serial.print(SERVO_PULSE_RUN);
  Serial.println(F(" us"));
  servoWriteUs(SERVO_PULSE_RUN);
  delay(SERVO_MOVE_MS);
  Serial.println(F("[SERVO] xong"));
}
