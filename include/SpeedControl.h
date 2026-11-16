#pragma once
// Dong bo toc do 2 banh:
//  K: tu lay mau PWM -> toc do (xung/s) cho tung dong co
//  T: chay 2 s, moi 20 ms chinh PWM tung banh (PWM nen + PI toc do + bu lech tong xung)
#include <Arduino.h>

void speedCalibrationStart();                              // Lenh K. Nguoi goi phai stopAll() truoc
void speedSyncStart();                                     // Lenh T. Nguoi goi phai stopAll() truoc
void speedControlStop(const __FlashStringHelper *reason);  // Huy K / ket thuc T neu dang chay
void speedControlUpdate(unsigned long now);                // Goi moi vong loop()
bool speedControlActive();                                 // K hoac T dang chay?
