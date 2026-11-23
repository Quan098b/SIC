#pragma once
// Servo tren D5, tao xung bang PHAN CUNG Timer3 (OC3A), 50 Hz.
// KHONG dung thu vien Servo.h: tren Mega no chiem Timer5 truoc tien, ma Timer5 dang lay mau encoder.
// Timer3 cung la PWM cua D2 / D3 -> khong analogWrite() D2, D3 nua.
#include <Arduino.h>

void servoInit();                    // Goi som trong setup(): dua servo ve SERVO_PULSE_RUN
void servoWriteUs(uint16_t us);      // Do rong xung (micro giay), kep 500..2500
uint16_t servoGetUs();
void servoTest();                    // Lenh J: len SERVO_PULSE_OBST, cho, ve SERVO_PULSE_RUN (chan ~2 s)
