#include "SpeedControl.h"
#include "config.h"
#include "Encoder.h"
#include "Motor.h"

// ============================================================================
// DONG BO TOC DO 2 BANH
//  K: tu lay mau PWM -> toc do (xung/s) cho tung dong co (1.8 s)
//  T: chay 2 s, moi 20 ms chinh PWM tung banh de toc do va TONG XUNG hai banh bang nhau
// Ghi chu: "so vong bang nhau" = so xung bang nhau, voi gia dinh hai dong co cung loai
// (cung so xung/vong va ti so truyen). Chua do so xung/vong thuc te.
// Hang so (CAL_*, CTRL_MS, KP_FACTOR, KI_FACTOR, K_SYNC...) nam trong config.h.
// ============================================================================

static bool  calActive = false, calDone = false, calMeasuring = false, calPausing = false;
static uint8_t calStep = 0;
static unsigned long calStepStart = 0, calT0us = 0;
static long  calC0L = 0, calC0R = 0;
static float calSpdL[CAL_N], calSpdR[CAL_N];   // xung/s, cung thu tu voi CAL_PWM

static bool  syncActive = false, syncMidTaken = false;
static unsigned long syncStart = 0, syncLastCtrlUs = 0, syncLastPrint = 0, syncMidMs = 0;
static long  sBaseL = 0, sBaseR = 0, sPrevL = 0, sPrevR = 0, sMidL = 0, sMidR = 0;
static float vTarget = 0, ffL = 0, ffR = 0, kpL = 0, kpR = 0, kiL = 0, kiR = 0;
static float iTermL = 0, iTermR = 0, uL = 0, uR = 0, vLf = 0, vRf = 0;

// Noi suy tren bang hieu chuan (CAL_PWM tang dan, toc do tang dan)
static float calPwmAt(uint8_t k)                 { return CAL_PWM[k]; }
static float calSpdAt(const float *s, uint8_t k) { return s[k]; }

static uint8_t calSegment(const float *s, float v) {
  uint8_t k = 0;
  while (k < CAL_N - 2 && v > calSpdAt(s, k + 1)) k++;
  return k;
}

static float pwmForSpeed(const float *s, float v) {
  uint8_t k = calSegment(s, v);
  float s0 = calSpdAt(s, k), s1 = calSpdAt(s, k + 1);
  if (s1 - s0 < 1.0f) return calPwmAt(k + 1);
  return calPwmAt(k) + (v - s0) * (calPwmAt(k + 1) - calPwmAt(k)) / (s1 - s0);
}

static float slopeAt(const float *s, float v) {          // dPWM / d(xung/s)
  uint8_t k = calSegment(s, v);
  float ds = calSpdAt(s, k + 1) - calSpdAt(s, k);
  return (ds < 1.0f) ? 0.0f : (calPwmAt(k + 1) - calPwmAt(k)) / ds;
}

static float speedForPwm(const float *s, float pwm) {
  uint8_t k = 0;
  while (k < CAL_N - 2 && pwm > calPwmAt(k + 1)) k++;
  float p0 = calPwmAt(k), p1 = calPwmAt(k + 1);
  return calSpdAt(s, k) + (pwm - p0) * (calSpdAt(s, k + 1) - calSpdAt(s, k)) / (p1 - p0);
}

static void applyCalStep() {
  setDirections(true, true);
  analogWrite(MOTOR_L_EN, CAL_PWM[calStep]);
  analogWrite(MOTOR_R_EN, CAL_PWM[calStep]);
  calStepStart = millis();
  calMeasuring = false;
  calPausing = false;
}

void speedCalibrationStart() {
  if (sideFault(true) || sideFault(false)) {
    Serial.println(F(">> TU CHOI: co chan dieu khien dang bi khoa bao ve."));
    printDriverFaults();
    return;
  }
  Serial.println(F(">> HIEU CHUAN (K): CA HAI banh, PWM 60 / 80 / 100 / 150."));
  Serial.println(F("   Moi muc chay rieng 1.9 s (do 1.0-1.9 s), dung 0.4 s giua cac muc, tong ~9 s."));
  Serial.println(F("   Banh phai duoc KE KHOI MAT DAT. Go S de dung ngay."));
  calDone = false;
  calStep = 0;
  applyCalStep();
  calActive = true;
}

static void abortCalibration(const __FlashStringHelper *reason) {
  calActive = false;
  motorsOff();
  Serial.print(F(">> HUY HIEU CHUAN ("));
  Serial.print(reason);
  Serial.println(F(")."));
}

static void finishCalibration() {
  calActive = false;
  motorsOff();
  Serial.println(F(">> KET QUA HIEU CHUAN (toc do do bang encoder, xung/s):"));
  Serial.println(F("   PWM | TRAI    | PHAI    | PHAI/TRAI"));
  bool ok = true;
  for (uint8_t i = 0; i < CAL_N; i++) {
    Serial.print(F("   "));
    Serial.print(CAL_PWM[i]);
    Serial.print(F(" | "));
    Serial.print(calSpdL[i], 0);
    Serial.print(F(" | "));
    Serial.print(calSpdR[i], 0);
    Serial.print(F(" | "));
    if (calSpdL[i] > 1.0f) Serial.println(calSpdR[i] / calSpdL[i], 3);
    else Serial.println('-');
    if (i > 0 && (calSpdL[i] <= calSpdL[i - 1] || calSpdR[i] <= calSpdR[i - 1])) ok = false;  // PWM tang ma toc do khong tang
  }
  // Banh phai quay duoc tu PWM 80 tro len
  if (calSpdL[1] < 100.0f || calSpdR[1] < 100.0f) ok = false;
  calDone = ok;
  if (ok) {
    Serial.println(F("   -> Hieu chuan HOP LE. Go T de chay dong bo 2 s."));
  } else {
    Serial.println(F("   -> [LOI] Bang khong hop le (toc do khong tang theo PWM hoac banh khong quay o PWM 80)."));
    Serial.println(F("      Kiem tra nguon, banh bi ket, roi go K lai."));
  }
}

static void updateCalibration(unsigned long now) {
  if (calPausing) {                                   // Dang nghi giua 2 muc (dong co tat)
    if (now - calStepStart >= CAL_PAUSE_MS) applyCalStep();
    return;
  }
  if (!calMeasuring) {
    if (now - calStepStart >= CAL_MEAS_START) {
      calC0L = encSnapL().count;
      calC0R = encSnapR().count;
      calT0us = micros();
      calMeasuring = true;
    }
    return;
  }
  if (now - calStepStart < CAL_RUN_MS) return;

  unsigned long dtUs = micros() - calT0us;
  long cL = encSnapL().count, cR = encSnapR().count;
  calSpdL[calStep] = (cL - calC0L) * 1.0e6f / dtUs;
  calSpdR[calStep] = (cR - calC0R) * 1.0e6f / dtUs;
  motorsOff();                                        // Moi lan chay lien tuc < 2 s
  Serial.print(F("   PWM "));
  Serial.print(CAL_PWM[calStep]);
  Serial.print(F(": TRAI "));
  Serial.print(calSpdL[calStep], 0);
  Serial.print(F(" | PHAI "));
  Serial.print(calSpdR[calStep], 0);
  Serial.println(F(" xung/s"));
  calStep++;
  if (calStep >= CAL_N) {
    finishCalibration();
  } else {
    calPausing = true;
    calStepStart = now;
  }
}

void speedSyncStart() {
  if (sideFault(true) || sideFault(false)) {
    Serial.println(F(">> TU CHOI: co chan dieu khien dang bi khoa bao ve."));
    printDriverFaults();
    return;
  }
  if (!calDone) {
    Serial.println(F(">> Chua co bang hieu chuan hop le. Go K truoc (sau moi lan reset can K lai)."));
    return;
  }
  // Muc tieu = toc do cua banh CHAM hon tai PWM hien tai -> ca hai banh deu dat duoc
  float spL = speedForPwm(calSpdL, motorGetPwm());
  float spR = speedForPwm(calSpdR, motorGetPwm());
  vTarget = (spL < spR) ? spL : spR;
  ffL = pwmForSpeed(calSpdL, vTarget);
  ffR = pwmForSpeed(calSpdR, vTarget);
  kpL = KP_FACTOR * slopeAt(calSpdL, vTarget);
  kpR = KP_FACTOR * slopeAt(calSpdR, vTarget);
  kiL = KI_FACTOR * slopeAt(calSpdL, vTarget);
  kiR = KI_FACTOR * slopeAt(calSpdR, vTarget);
  iTermL = iTermR = 0;
  uL = constrain(ffL, 0, PWM_MAX_TEST);
  uR = constrain(ffR, 0, PWM_MAX_TEST);
  vLf = vRf = vTarget;

  sBaseL = sPrevL = encSnapL().count;
  sBaseR = sPrevR = encSnapR().count;
  syncMidTaken = false;

  setDirections(true, true);
  analogWrite(MOTOR_L_EN, (uint8_t)(uL + 0.5f));
  analogWrite(MOTOR_R_EN, (uint8_t)(uR + 0.5f));
  syncActive = true;
  syncStart = syncLastPrint = millis();
  syncLastCtrlUs = micros();

  Serial.print(F(">> CHAY DONG BO 2 s | muc tieu = "));
  Serial.print(vTarget, 0);
  Serial.print(F(" xung/s (toc do banh cham hon o PWM "));
  Serial.print(motorGetPwm());
  Serial.print(F(") | PWM nen TRAI="));
  Serial.print(ffL, 1);
  Serial.print(F(" PHAI="));
  Serial.println(ffR, 1);
  Serial.println(F("   t(ms) | v TRAI | v PHAI | PWM TRAI | PWM PHAI | lech tong (T-P)"));
}

static void finishSync(const __FlashStringHelper *reason) {
  syncActive = false;
  motorsOff();
  unsigned long now = millis();
  long cL = encSnapL().count, cR = encSnapR().count;
  long totL = cL - sBaseL, totR = cR - sBaseR;
  long diff = totL - totR;
  float avg = (totL + totR) / 2.0f;

  Serial.print(F(">> KET THUC DONG BO ("));
  Serial.print(reason);
  Serial.print(F("), "));
  Serial.print(now - syncStart);
  Serial.println(F(" ms:"));
  Serial.print(F("   Tong xung TRAI = "));
  Serial.print(totL);
  Serial.print(F(" | PHAI = "));
  Serial.print(totR);
  Serial.print(F(" | lech = "));
  Serial.print(diff);
  Serial.print(F(" ("));
  Serial.print(avg > 0 ? 100.0f * diff / avg : 0.0f, 2);
  Serial.println(F(" %)"));
  if (syncMidTaken && now > syncMidMs) {
    float dt = (now - syncMidMs) / 1000.0f;
    float vL = (cL - sMidL) / dt, vR = (cR - sMidR) / dt;
    Serial.print(F("   Toc do TB tu giay thu 1: TRAI = "));
    Serial.print(vL, 0);
    Serial.print(F(" | PHAI = "));
    Serial.print(vR, 0);
    Serial.print(F(" xung/s | PHAI/TRAI = "));
    Serial.println(vL > 1.0f ? vR / vL : 0.0f, 3);
  }
  Serial.print(F("   PWM cuoi: TRAI = "));
  Serial.print(uL, 1);
  Serial.print(F(" | PHAI = "));
  Serial.println(uR, 1);
}

static void updateSync(unsigned long now) {
  if (now - syncStart >= RUN_LIMIT_MS) {
    finishSync(F("het 2 s"));
    return;
  }
  unsigned long nowUs = micros();
  if (nowUs - syncLastCtrlUs < CTRL_MS * 1000UL) return;
  float dt = (nowUs - syncLastCtrlUs) / 1.0e6f;
  syncLastCtrlUs = nowUs;

  long cL = encSnapL().count, cR = encSnapR().count;
  float vL = (cL - sPrevL) / dt, vR = (cR - sPrevR) / dt;
  sPrevL = cL;
  sPrevR = cR;
  vLf = 0.6f * vLf + 0.4f * vL;          // Loc nhe nhieu luong tu hoa
  vRf = 0.6f * vRf + 0.4f * vR;

  float eL = vTarget - vLf, eR = vTarget - vRf;
  long diff = (cL - sBaseL) - (cR - sBaseR);    // >0: banh trai da quay nhieu hon

  float rawL = ffL + kpL * eL + iTermL - K_SYNC * diff;
  float rawR = ffR + kpR * eR + iTermR + K_SYNC * diff;
  // Chong bao hoa tich phan: chi tich phan khi dau ra chua cham gioi han
  if (rawL > 0 && rawL < PWM_MAX_TEST) iTermL += kiL * eL * dt;
  if (rawR > 0 && rawR < PWM_MAX_TEST) iTermR += kiR * eR * dt;
  uL = constrain(rawL, 0, PWM_MAX_TEST);
  uR = constrain(rawR, 0, PWM_MAX_TEST);
  analogWrite(MOTOR_L_EN, (uint8_t)(uL + 0.5f));
  analogWrite(MOTOR_R_EN, (uint8_t)(uR + 0.5f));

  if (!syncMidTaken && now - syncStart >= 1000) {
    sMidL = cL; sMidR = cR; syncMidMs = now; syncMidTaken = true;
  }
  if (now - syncLastPrint >= SYNC_PRINT_MS) {
    syncLastPrint = now;
    Serial.print(F("   "));
    Serial.print(now - syncStart);
    Serial.print(F(" | "));
    Serial.print(vLf, 0);
    Serial.print(F(" | "));
    Serial.print(vRf, 0);
    Serial.print(F(" | "));
    Serial.print(uL, 1);
    Serial.print(F(" | "));
    Serial.print(uR, 1);
    Serial.print(F(" | "));
    Serial.println(diff);
  }
}

// ---------------- Giao dien module ----------------
void speedControlStop(const __FlashStringHelper *reason) {
  if (calActive) abortCalibration(reason);
  if (syncActive) finishSync(reason);
}

void speedControlUpdate(unsigned long now) {
  if (calActive)  updateCalibration(now);
  if (syncActive) updateSync(now);
}

bool speedControlActive() {
  return calActive || syncActive;
}
