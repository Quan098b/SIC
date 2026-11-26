#pragma once
// Hai dong co JGB37-520 qua XY-160D. Chan / kenh / chieu quay lay tu config.h.
// Dong co LUON dung khi khoi dong. Moi lan chay L/R/B toi da RUN_LIMIT_MS.
#include <Arduino.h>

enum RunMode : uint8_t { RUN_NONE, RUN_LEFT, RUN_RIGHT, RUN_BOTH };

// ---- Khoi tao / an toan ----
void motorInit();                 // Moi chan dieu khien = LOW, kiem tra doc lai, khoa chan loi
void motorsOff();                 // Moi chan dieu khien (tru chan bi khoa) = LOW
void setDirections(bool left, bool right);   // Dat chieu TIEN co dinh cho dong co duoc chon
bool sideFault(bool left);        // Dong co ben nay co chan bi khoa bao ve?
void printDriverFaults();

// ---- Chay thu L / R / B ----
void motorStartRun(RunMode m);    // Nguoi goi phai stopAll() truoc (nhu ban goc)
bool motorRunActive();
bool motorRunExpired(unsigned long now);     // Da chay du RUN_LIMIT_MS?
void motorRunProgress(unsigned long now);    // In tien trinh moi RUN_PRINT_MS
void motorFinishRun(const __FlashStringHelper *reason, bool quiet);  // Phan cuoi cua stopAll()

// ---- Chay tien 2 banh cho che do tu chay theo mau (LineLearning) ----
// Tu choi (tra false) neu co chan bi khoa bao ve. PWM bi gioi han <= PWM_MAX_TEST.
// Khong tu dung theo thoi gian: nguoi goi chiu trach nhiem gioi han thoi gian; motorsOff() de dung.
bool motorDriveForward(uint8_t pwm);
bool motorDriveLR(uint8_t pwmLeft, uint8_t pwmRight);   // Ca 2 banh TIEN, PWM rieng tung banh (bam line)
bool motorDriveLRDir(uint8_t pwmLeft, uint8_t pwmRight, bool forward);  // forward = false: ca 2 banh LUI
void motorBrake();                // PHANH noi tat ca 2 banh (IN = HIGH ca 2 chan, EN = 255). motorsOff() de nha
void motorDriveSigned(int16_t left, int16_t right);  // Moi banh: > 0 tien, < 0 lui (|v| = PWM), 0 = phanh
bool motorDriveCheck();           // Doc lai IN1..IN4 dang khop muc ghi? (false = loi driver/chap)
bool motorIsDriving();            // Dang chay L/R/B hoac chay tien tu dong

// ---- PWM cho lan chay sau (+ / -) ----
uint8_t motorGetPwm();
uint8_t motorAdjustPwm(bool up);  // Tra ve PWM moi (40..150)

// ---- Chan doan (G, 1..7) ----
void printGpioTable();
void motorStartPinTest(uint8_t i);                        // Nguoi goi phai stopAll() truoc
void motorEndPinTest(const __FlashStringHelper *reason);  // Ket thuc neu dang thu chan
void motorDiagUpdate(unsigned long now);                  // Het PIN_TEST_MS -> tra chan ve LOW
