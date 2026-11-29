#pragma once
// 4 cam bien sieu am (HC-SR04): 0 = truoc PHAI, 1 = truoc TRAI, 2 = sau TRAI, 3 = sau PHAI.
// Chan trong config.h (SONAR_TRIG / SONAR_ECHO). Do bang micros() (khong pulseIn: ngat encoder 20 kHz
// lam pulseIn sai), toi da ~3 ms moi lan do. Moi lan goi sonarUpdate do 1 cam bien trong 'mask'.
#include <Arduino.h>

const uint8_t SONAR_COUNT = 4;
const uint8_t SONAR_FRONT_MASK = 0x03;   // Cam bien 1, 2
const uint8_t SONAR_REAR_MASK  = 0x0C;   // Cam bien 3, 4

void sonarInit();
void sonarUpdate(unsigned long now, uint8_t mask);  // Do xoay vong cac cam bien trong mask (0 = khong do)
int  sonarMm(uint8_t i);                 // Lan do gan nhat (mm), -1 = khong co vat trong tam / chua do
int8_t sonarNear(uint8_t mask);          // Cam bien dau tien trong mask thay vat < SONAR_STOP_MM (da xac nhan), -1 neu khong
bool sonarClear(uint8_t mask);           // Moi cam bien trong mask da "het vat" (da xac nhan)?
void sonarReset();                       // Xoa bo dem xac nhan (khi doi huong / chay lai)
void sonarSetStop(int stopMm, int clearMm); // Doi nguong dung / het vat luc chay (doi -> xoa bo dem)
const __FlashStringHelper *sonarName(uint8_t i);
void sonarPrint();                       // Lenh U: do ngay ca 4 cam bien
