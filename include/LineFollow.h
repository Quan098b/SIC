#pragma once
// Bam line bang thanh line TRUOC (8 mat, kenh FRONT_BASE_CH..+7 trong config.h).
//  - Hieu chuan (nut D36): keo thanh truoc qua lai ngang vach den, luu trang/den tung mat vao EEPROM.
//  - Chay (nut D37 hoac lenh F): bo PD theo vi tri line, 2 banh tien voi PWM rieng.
//  - Dung: nut D37 lan nua, S, lenh khac, mat line, het thoi gian, banh khong quay, loi driver.
// Dung lai LineSensor (doc ADC), Motor (dieu khien), Encoder (kiem tra banh quay).
#include <Arduino.h>

void lfLoadSaved();                                // Sau Serial.begin(): nap hieu chuan tu EEPROM
void lfCalibrateStart();                           // Nut D36. Nguoi goi phai stopAll() truoc
void lfStart();                                    // Nut D37 / lenh F. Nguoi goi phai stopAll() truoc
bool lfRunning();
bool lfBusy();                                     // Dang hieu chuan hoac dang chay
void lfStop(const __FlashStringHelper *reason);    // Goi tu stopAll()
void lfUpdate(unsigned long now);                  // Goi moi vong loop()
void lfPrintStatus();                              // In trong lenh M
