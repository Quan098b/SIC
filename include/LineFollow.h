#pragma once
// Bam line bang thanh line TRUOC (8 mat noi truc tiep A8..A15; thanh SAU A0..A7 chi lay mau / xem, LINE_PINS trong config.h).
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
void lfStart(bool backupFirst, uint8_t startPoint = 1);   // startPoint 2..5 = bo qua cac diem truoc (nut 2..5), 6 = sang tru doi thu (nut 6)                  // true (D50 / F / D40 khi dung yen): lui toi khi thanh TRUOC thay line (<= LF_BACKUP_MAX_MS) roi bam line
bool lfRunning();
bool lfBusy();                                     // Dang hieu chuan hoac dang chay
void lfStop(const __FlashStringHelper *reason);    // Goi tu stopAll()
void lfUpdate(unsigned long now);                  // Goi moi vong loop()
void lfPrintStatus();                              // In trong lenh M
bool lfAtObstacle();                               // Dang DUNG HAN (vat can laser / sieu am)?
uint8_t lfSonarMask();                             // Cam bien sieu am can do theo huong dang chay
void lfMeasureBackup();                            // Lenh I: lui cham, in so xung + mat thay den (do moc tren san)
void lfTune(char what, float v);                   // 'P'/'I'/'D' (PID), 'V' (PWM nen), 'C' (giam toc khi cua)
void lfPrintTune();                                // In he so PID + PWM nen hien tai
void lfAnnoyReturn();                              // Lenh Q: gia lap R1 gap WIP -> thoi quay nhieu, tien ve
void lfContinue();                                 // Nut D40: di tiep (servo ve 840 cung luc) / bat dau chay
bool lfGo(uint8_t bar);                            // Nut D42 (bar 1, LUI) / D44 (bar 0, TIEN): o moi truong hop
