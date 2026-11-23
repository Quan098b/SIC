#pragma once
// Bam line bang thanh line TRUOC (8 mat noi truc tiep A0..A7; thanh SAU A8..A15 chi lay mau / xem, LINE_PINS trong config.h).
//  - Hieu chuan 2 buoc (nut D36): lan 1 tren VACH DEN, lan 2 (trong LF_CAL_WAIT_MS) tren NEN TRANG.
//    Moi buoc lay trung binh + lech chuan, luu EEPROM ngay. Mat hong / nhieu bi loai rieng.
//  - Chay (nut D37 hoac lenh F): bo PD theo vi tri line, 2 banh tien voi PWM rieng.
//  - Dung: nut D37 lan nua, S, lenh khac, het thoi gian, banh khong quay, loi driver
//    (che do thuong: ca mat line; che do thu: mat line -> banh dung cho).
// Dung lai LineSensor (doc ADC), Motor (dieu khien), Encoder (kiem tra banh quay).
#include <Arduino.h>

void lfLoadSaved();                                // Sau Serial.begin(): nap hieu chuan tu EEPROM
// bar: 0 = thanh TRUOC (nut D48), 1 = thanh SAU (nut D52)
bool lfCalNextIsWhite(uint8_t bar);                // Lan nhan nay la buoc TRANG? (goi TRUOC stopAll)
void lfCalibrateStart(uint8_t bar, bool whiteStep); // Nguoi goi phai stopAll() truoc
void lfStart();                                    // Nut D37 / lenh F. Nguoi goi phai stopAll() truoc
bool lfRunning();
bool lfBusy();                                     // Dang hieu chuan hoac dang chay
void lfStop(const __FlashStringHelper *reason);    // Goi tu stopAll()
void lfUpdate(unsigned long now);                  // Goi moi vong loop()
void lfPrintStatus();                              // In trong lenh M
bool lfAtObstacle();                               // Dang DUNG HAN truoc vat can?
void lfContinue();                                 // Nut D40: di tiep (servo ve 840 cung luc) / bat dau chay
bool lfGo(uint8_t bar);                            // Nut D42 (bar 1, LUI) / D44 (bar 0, TIEN): o moi truong hop
