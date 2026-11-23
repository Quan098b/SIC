#pragma once
// Hoc mau line bang 2 nut (D51 = LINE TRUOC, D49 = LINE SAU), so khop mau va chay thu an toan.
//
// Trang thai: DISARMED (mac dinh sau reset) / ARMED / LEARNING / FAULT.
// Chi chay dong co khi ARMED va (MATCH_TRUOC || MATCH_SAU); moi lan toi da AUTO_RUN_MAX_MS.
// Dung lai cac module LineSensor / Motor / Encoder - khong tu doc ADC hay dieu khien chan dong co.
#include <Arduino.h>

void   learnInit();                          // Cau hinh 6 nut INPUT_PULLUP
int8_t learnPollButtons(unsigned long now);  // -1: khong co; 0: lay mau TRUOC; 1: chay; 2: lay mau SAU; 3: di tiep; 4: lui; 5: tien
bool   learnIsLearning();
void   learnIgnorePress(bool front);         // Bao bo qua nut khi dang hoc mau
void   learnStart(bool front);               // Bat dau hoc 3 s. Nguoi goi phai stopAll() truoc

// Goi moi vong loop(). otherModeBusy = K/T hoac L/R/B dang chay -> tam dung theo doi mau.
void learnUpdate(unsigned long now, bool otherModeBusy);

// Goi tu stopAll(): huy hoc mau (giu mau cu), dung chay tu dong, DISARM. Khong xoa FAULT.
void learnStop(const __FlashStringHelper *reason);

void learnLoadSaved();    // Sau Serial.begin(): nap mau tu EEPROM (khong ARM)
void learnClearSaved();   // Lenh C: xoa mau RAM + EEPROM. Nguoi goi phai stopAll() truoc
bool learnIsArmed();
bool learnReadyToArm();   // Co mau hop le, khong FAULT, khong dang hoc
void learnArm();          // Lenh A (khi dang ARMED: tai kich hoat)
void learnDisarm();       // Lenh N (cung xoa FAULT)
void learnPrintStatus();  // Lenh M
