#include "LineFollow.h"
#include <EEPROM.h>
#include <math.h>
#include <stddef.h>
#include <string.h>
#include "config.h"
#include "LineSensor.h"
#include "Motor.h"
#include "Encoder.h"

// ============================================================================
// BAM LINE BANG THANH TRUOC
//   Hieu chuan 2 buoc (D36): DEN roi TRANG, moi buoc lay trung binh + lech chuan LF_CAL_MS.
//   Moi mat co nguong rieng (tu mau den/trang), hysteresis LF_ON/LF_OFF, loc EMA.
//   Mat hong / nhieu / tuong phan thap bi loai khoi phep tinh.
// ============================================================================
enum LfState : uint8_t { LF_IDLE, LF_CAL_BLACK, LF_CAL_WHITE, LF_RUNNING };
static LfState lfState = LF_IDLE;

enum : uint8_t { HAS_BLACK = 0x01, HAS_WHITE = 0x02, HAS_BOTH = 0x03 };
enum EyeErr : uint8_t { EYE_OK = 0, EYE_NO_DATA, EYE_RAIL, EYE_NOISY, EYE_LOW_CONTRAST };

struct LfCal {
  uint8_t flags;                       // HAS_BLACK | HAS_WHITE
  int16_t white[EYES_PER_LINE];        // Trung binh tren nen trang
  int16_t black[EYES_PER_LINE];        // Trung binh tren vach den
  uint8_t whiteStd[EYES_PER_LINE];     // Lech chuan (ADC, cat 255)
  uint8_t blackStd[EYES_PER_LINE];
};
static LfCal cal;
static uint8_t validMask = 0;          // Bit i = mat S(i+1) hop le (tinh lai sau moi lan nap / hieu chuan)

// Dang lay mau
static unsigned long calStartMs = 0;
static uint16_t calN = 0;
static uint32_t calSum[EYES_PER_LINE], calSumSq[EYES_PER_LINE];
static int16_t calMin[EYES_PER_LINE], calMax[EYES_PER_LINE];
static bool whitePending = false;      // Vua xong buoc DEN -> lan nhan D36 tiep la buoc TRANG
static unsigned long whitePendingMs = 0;

// Dang chay
static unsigned long runStartMs = 0, lastCtrlMs = 0, lastPrintMs = 0, lastSeenMs = 0;
static unsigned long driveStartMs = 0, winMs = 0, prMs = 0;
static float filt[EYES_PER_LINE];
static bool eyeOn[EYES_PER_LINE];
static int lastRaw[EYES_PER_LINE];
static float curPos = 0, lastPos = 0, prevErr = 0;
static uint8_t curL = 0, curR = 0;
static bool driving = false;
static uint8_t seenCnt = 0, lostCnt = 0;
static EncSnap startL, startR;
static long winL = 0, winR = 0, prL = 0, prR = 0;

// ---------------- Danh gia tung mat ----------------
static EyeErr evalEye(uint8_t i) {
  if ((cal.flags & HAS_BOTH) != HAS_BOTH) return EYE_NO_DATA;
  int w = cal.white[i], b = cal.black[i];
  if ((w <= LF_ADC_RAIL_LO && b <= LF_ADC_RAIL_LO) || (w >= LF_ADC_RAIL_HI && b >= LF_ADC_RAIL_HI)) return EYE_RAIL;
  uint8_t sd = cal.whiteStd[i] > cal.blackStd[i] ? cal.whiteStd[i] : cal.blackStd[i];
  if (sd > LF_EYE_MAX_STD) return EYE_NOISY;
  int c = abs(w - b);
  if (c < LF_EYE_MIN_CONTRAST || c < LF_EYE_NOISE_RATIO * sd) return EYE_LOW_CONTRAST;
  return EYE_OK;
}

static void recomputeMask() {
  validMask = 0;
  for (uint8_t i = 0; i < EYES_PER_LINE; i++) {
    if (evalEye(i) == EYE_OK) validMask |= (uint8_t)(1 << i);
  }
}

static uint8_t validCount() {
  uint8_t n = 0;
  for (uint8_t i = 0; i < EYES_PER_LINE; i++) if (validMask & (1 << i)) n++;
  return n;
}

static bool eyeValid(uint8_t i) { return validMask & (1 << i); }

// Muc ADC tai do den chuan hoa d (0 = trang, 1 = den)
static int levelAt(uint8_t i, float d) {
  return (int)(cal.white[i] + d * (cal.black[i] - cal.white[i]) + 0.5f);
}

static float eyeD(uint8_t i, float x) {
  float span = (float)(cal.black[i] - cal.white[i]);
  if (span == 0) return 0;
  float d = (x - cal.white[i]) / span;
  if (d < 0) d = 0;
  if (d > 1) d = 1;
  return d;
}

static const __FlashStringHelper *eyeErrText(EyeErr e) {
  switch (e) {
    case EYE_OK:           return F("HOP LE");
    case EYE_NO_DATA:      return F("chua du mau den + trang");
    case EYE_RAIL:         return F("LOI: gia tri dinh 0/1023 (day ho / chap?)");
    case EYE_NOISY:        return F("LOAI: qua nhieu");
    case EYE_LOW_CONTRAST: return F("LOAI: trang/den chenh qua it");
  }
  return F("?");
}

// ---------------- EEPROM ----------------
struct StoredCal {
  uint16_t magic;
  uint8_t  version;
  uint8_t  eyes;
  uint8_t  flags;
  int16_t  white[EYES_PER_LINE];
  int16_t  black[EYES_PER_LINE];
  uint8_t  whiteStd[EYES_PER_LINE];
  uint8_t  blackStd[EYES_PER_LINE];
  uint16_t check;
};
static_assert(EEPROM_LF_ADDR + (int)sizeof(StoredCal) <= 4096, "Vuot dung luong EEPROM Mega");
static_assert(EEPROM_LF_ADDR >= EEPROM_PATTERN_ADDR + 2 * EEPROM_PATTERN_STRIDE, "Vung EEPROM bam line de len mau MATCH");

static uint16_t fletcher16(const uint8_t *data, size_t len) {
  uint16_t s1 = 0, s2 = 0;
  for (size_t i = 0; i < len; i++) {
    s1 = (s1 + data[i]) % 255;
    s2 = (s2 + s1) % 255;
  }
  return (uint16_t)((s2 << 8) | s1);
}

static void saveCal() {
  StoredCal s;
  memset(&s, 0, sizeof(s));
  s.magic = EEPROM_LF_MAGIC;
  s.version = EEPROM_LF_VERSION;
  s.eyes = EYES_PER_LINE;
  s.flags = cal.flags;
  for (uint8_t i = 0; i < EYES_PER_LINE; i++) {
    s.white[i] = cal.white[i];
    s.black[i] = cal.black[i];
    s.whiteStd[i] = cal.whiteStd[i];
    s.blackStd[i] = cal.blackStd[i];
  }
  s.check = fletcher16((const uint8_t *)&s, offsetof(StoredCal, check));
  EEPROM.put(EEPROM_LF_ADDR, s);
}

// 0 = chua co, 1 = nap OK, 2 = loi checksum / du lieu, 3 = phien ban cu
static uint8_t loadCal() {
  StoredCal s;
  EEPROM.get(EEPROM_LF_ADDR, s);
  if (s.magic != EEPROM_LF_MAGIC) return 0;
  if (s.version != EEPROM_LF_VERSION) return 3;
  if (s.eyes != EYES_PER_LINE) return 2;
  if (s.check != fletcher16((const uint8_t *)&s, offsetof(StoredCal, check))) return 2;
  for (uint8_t i = 0; i < EYES_PER_LINE; i++) {
    if (s.white[i] < 0 || s.white[i] > 1023 || s.black[i] < 0 || s.black[i] > 1023) return 2;
  }
  cal.flags = s.flags & HAS_BOTH;
  for (uint8_t i = 0; i < EYES_PER_LINE; i++) {
    cal.white[i] = s.white[i];
    cal.black[i] = s.black[i];
    cal.whiteStd[i] = s.whiteStd[i];
    cal.blackStd[i] = s.blackStd[i];
  }
  recomputeMask();
  return 1;
}

// ---------------- In bang hieu chuan ----------------
static void printCalTable() {
  Serial.print(F("[LF CAL] Mau: DEN="));
  Serial.print((cal.flags & HAS_BLACK) ? F("CO") : F("CHUA"));
  Serial.print(F(" TRANG="));
  Serial.println((cal.flags & HAS_WHITE) ? F("CO") : F("CHUA"));
  for (uint8_t i = 0; i < EYES_PER_LINE; i++) {
    Serial.print(F("  S"));
    Serial.print(i + 1);
    Serial.print(F(": den="));
    if (cal.flags & HAS_BLACK) { Serial.print(cal.black[i]); Serial.print(F("+-")); Serial.print(cal.blackStd[i]); }
    else Serial.print('-');
    Serial.print(F(" trang="));
    if (cal.flags & HAS_WHITE) { Serial.print(cal.white[i]); Serial.print(F("+-")); Serial.print(cal.whiteStd[i]); }
    else Serial.print('-');
    EyeErr e = evalEye(i);
    if ((cal.flags & HAS_BOTH) == HAS_BOTH) {
      Serial.print(F(" chenh="));
      Serial.print(abs(cal.white[i] - cal.black[i]));
      if (e == EYE_OK) {
        Serial.print(F(" nguong BAT="));
        Serial.print(levelAt(i, LF_ON));
        Serial.print(F(" TAT="));
        Serial.print(levelAt(i, LF_OFF));
        if (cal.black[i] > cal.white[i]) Serial.print(F(" (den CAO hon trang)"));
      }
    }
    Serial.print(F(" -> "));
    Serial.println(eyeErrText(e));
  }
  if ((cal.flags & HAS_BOTH) == HAS_BOTH) {
    uint8_t n = validCount();
    bool left = validMask & 0x0F, right = validMask & 0xF0;
    Serial.print(F("[LF CAL] Mat hop le: "));
    Serial.print(n);
    Serial.print(F("/8 (can >= "));
    Serial.print(LF_MIN_VALID_EYES);
    Serial.print(F(") -> "));
    if (n < LF_MIN_VALID_EYES) Serial.println(F("KHONG DU, CHUA CHO CHAY. Kiem tra do cao thanh (3-8 mm) / nguon, hieu chuan lai."));
    else if (!left || !right) Serial.println(F("DU nhung chi 1 nua thanh co mat hop le -> bam line kem, nen sua."));
    else Serial.println(F("DU, nhan D37 de chay."));
  }
}

void lfLoadSaved() {
  uint8_t r = loadCal();
  Serial.print(F("[EEPROM] Hieu chuan bam line (thanh TRUOC): "));
  if (r == 1) {
    Serial.print(F("DA NAP (DEN="));
    Serial.print((cal.flags & HAS_BLACK) ? F("CO") : F("CHUA"));
    Serial.print(F(" TRANG="));
    Serial.print((cal.flags & HAS_WHITE) ? F("CO") : F("CHUA"));
    Serial.print(F(") | mat hop le "));
    Serial.print(validCount());
    Serial.println(F("/8 (lenh M xem chi tiet)"));
  } else if (r == 0) {
    Serial.println(F("chua co -> D36 tren vach DEN, roi D36 tren nen TRANG"));
  } else if (r == 3) {
    Serial.println(F("phien ban cu (khong co mau den/trang rieng) -> hieu chuan lai"));
  } else {
    Serial.println(F("du lieu loi -> bo qua, hieu chuan lai"));
  }
}

// ---------------- Hieu chuan ----------------
bool lfCalNextIsWhite() {
  return whitePending && millis() - whitePendingMs < LF_CAL_WAIT_MS;
}

void lfCalibrateStart(bool whiteStep) {
  whitePending = false;
  for (uint8_t i = 0; i < EYES_PER_LINE; i++) {
    calSum[i] = 0;
    calSumSq[i] = 0;
    calMin[i] = 1023;
    calMax[i] = 0;
  }
  calN = 0;
  calStartMs = millis();
  lfState = whiteStep ? LF_CAL_WHITE : LF_CAL_BLACK;
  Serial.print(F("[LF CAL] BUOC "));
  Serial.print(whiteStep ? F("2/2 - TRANG: giu thanh truoc YEN tren NEN TRANG ")
                         : F("1/2 - DEN: giu thanh truoc YEN tren VACH DEN (che ca 8 mat) "));
  Serial.print(LF_CAL_MS);
  Serial.println(F(" ms. Dong co dung."));
}

static void finishCalStep(unsigned long now) {
  bool white = (lfState == LF_CAL_WHITE);
  lfState = LF_IDLE;
  Serial.print(F("[LF CAL] "));
  Serial.print(white ? F("TRANG") : F("DEN"));
  Serial.print(F(": "));
  Serial.print(calN);
  Serial.print(F(" lan doc trong "));
  Serial.print(now - calStartMs);
  Serial.println(F(" ms"));
  if (calN < LF_CAL_MIN_SAMPLES) {
    Serial.println(F("[LF CAL] KHONG HOP LE: qua it lan doc -> giu hieu chuan cu."));
    return;
  }
  for (uint8_t i = 0; i < EYES_PER_LINE; i++) {
    float mean = (float)calSum[i] / calN;
    float var = (float)calSumSq[i] / calN - mean * mean;
    float sd = var > 0 ? sqrtf(var) : 0;
    int16_t m = (int16_t)(mean + 0.5f);
    uint8_t s = sd > 255 ? 255 : (uint8_t)(sd + 0.5f);
    if (white) { cal.white[i] = m; cal.whiteStd[i] = s; }
    else       { cal.black[i] = m; cal.blackStd[i] = s; }
    Serial.print(F("  S"));
    Serial.print(i + 1);
    Serial.print(F(": TB="));
    Serial.print(m);
    Serial.print(F(" lech chuan="));
    Serial.print(s);
    Serial.print(F(" min="));
    Serial.print(calMin[i]);
    Serial.print(F(" max="));
    Serial.print(calMax[i]);
    if (m <= LF_ADC_RAIL_LO || m >= LF_ADC_RAIL_HI) Serial.print(F("  <- BAT THUONG: sat 0/1023"));
    else if (s > LF_EYE_MAX_STD) Serial.print(F("  <- NHIEU"));
    Serial.println();
  }
  cal.flags |= white ? HAS_WHITE : HAS_BLACK;
  recomputeMask();
  saveCal();
  StoredCal chk;
  EEPROM.get(EEPROM_LF_ADDR, chk);
  bool ok = chk.check == fletcher16((const uint8_t *)&chk, offsetof(StoredCal, check)) && chk.flags == cal.flags;
  Serial.print(F("[LF CAL] Da luu EEPROM (doc lai: "));
  Serial.print(ok ? F("OK") : F("LOI!"));
  Serial.println(')');
  if (!white) {
    whitePending = true;
    whitePendingMs = millis();
    Serial.print(F("[LF CAL] TIEP: dat thanh truoc tren NEN TRANG roi nhan D36 trong "));
    Serial.print(LF_CAL_WAIT_MS / 1000);
    Serial.println(F(" s."));
  }
  if ((cal.flags & HAS_BOTH) == HAS_BOTH) printCalTable();
}

static void updateCalibration(unsigned long now) {
  if (now - calStartMs >= LF_CAL_MS) {
    finishCalStep(now);
    return;
  }
  if (calN >= LF_CAL_MAX_SAMPLES) return;
  int raw[EYES_PER_LINE];
  lineReadBar(true, raw);
  for (uint8_t i = 0; i < EYES_PER_LINE; i++) {
    calSum[i] += (uint32_t)raw[i];
    calSumSq[i] += (uint32_t)raw[i] * (uint32_t)raw[i];
    if (raw[i] < calMin[i]) calMin[i] = raw[i];
    if (raw[i] > calMax[i]) calMax[i] = raw[i];
  }
  calN++;
}

// ---------------- Phat hien line ----------------
// Doc 8 mat, loc EMA, hysteresis tung mat hop le. Tra ve true neu co it nhat 1 mat BAT.
static bool readLine(float &pos) {
  lineReadBar(true, lastRaw);
  float sum = 0, wsum = 0;
  bool any = false;
  for (uint8_t i = 0; i < EYES_PER_LINE; i++) {
    if (!eyeValid(i)) { eyeOn[i] = false; continue; }
    filt[i] += LF_EMA * (lastRaw[i] - filt[i]);
    float d = eyeD(i, filt[i]);
    if (eyeOn[i]) { if (d <= LF_OFF) eyeOn[i] = false; }
    else if (d >= LF_ON) eyeOn[i] = true;
    if (eyeOn[i]) any = true;
    if (d >= LF_NOISE) {
      sum += d;
      wsum += d * (i - 3.5f);
    }
  }
  if (!any || sum <= 0) return false;
  pos = wsum / sum;
  return true;
}

// Khoi tao bo loc tu so doc hien tai. So doc nay KHONG dung lam muc trang (muc trang chi lay tu hieu chuan).
static void primeFilter() {
  lineReadBar(true, lastRaw);
  for (uint8_t i = 0; i < EYES_PER_LINE; i++) {
    filt[i] = lastRaw[i];
    eyeOn[i] = eyeValid(i) && eyeD(i, filt[i]) >= LF_ON;
  }
}

// Vi tri tu bo loc hien tai (dung khi chua chay)
static bool currentPos(float &pos) {
  float sum = 0, wsum = 0;
  bool any = false;
  for (uint8_t i = 0; i < EYES_PER_LINE; i++) {
    if (!eyeValid(i)) continue;
    float d = eyeD(i, filt[i]);
    if (eyeOn[i]) any = true;
    if (d >= LF_NOISE) { sum += d; wsum += d * (i - 3.5f); }
  }
  if (sum > 0) pos = wsum / sum;
  return any && sum > 0;
}

static void printEyes() {
  Serial.print(F(" | ADC"));
  for (uint8_t i = 0; i < EYES_PER_LINE; i++) {
    Serial.print(' ');
    Serial.print(lastRaw[i]);
    if (!eyeValid(i)) Serial.print('x');
    else if (eyeOn[i]) Serial.print('*');
  }
}

// ---------------- Chay bam line ----------------
static void finishRun(const __FlashStringHelper *reason) {
  motorsOff();
  lfState = LF_IDLE;
  driving = false;
  EncSnap l = encSnapL(), r = encSnapR();
  Serial.print(F("[LF] DUNG ("));
  Serial.print(reason);
  Serial.print(F(") sau "));
  Serial.print(millis() - runStartMs);
  Serial.print(F(" ms | xung TRAI="));
  Serial.print(l.count - startL.count);
  Serial.print(F(" PHAI="));
  Serial.print(r.count - startR.count);
  Serial.print(F(" | encoder loi="));
  Serial.println((l.invalid - startL.invalid) + (r.invalid - startR.invalid));
}

void lfStart() {
  if ((cal.flags & HAS_BOTH) != HAS_BOTH) {
    Serial.print(F("[LF] TU CHOI: chua du mau hieu chuan (DEN="));
    Serial.print((cal.flags & HAS_BLACK) ? F("CO") : F("CHUA"));
    Serial.print(F(" TRANG="));
    Serial.print((cal.flags & HAS_WHITE) ? F("CO") : F("CHUA"));
    Serial.println(F("). D36 tren vach DEN, roi D36 tren nen TRANG."));
    return;
  }
  if (validCount() < LF_MIN_VALID_EYES) {
    Serial.print(F("[LF] TU CHOI: chi "));
    Serial.print(validCount());
    Serial.print(F(" mat hop le (can >= "));
    Serial.print(LF_MIN_VALID_EYES);
    Serial.println(F("). Lenh M xem tung mat."));
    return;
  }
  if (sideFault(true) || sideFault(false)) {
    Serial.println(F("[LF] TU CHOI: chan driver dang bi khoa bao ve (xem G)."));
    return;
  }
  primeFilter();
  float pos = 0;
  bool seen = currentPos(pos);
  if (!seen && !LF_TEST_MODE) {
    Serial.print(F("[LF] TU CHOI: khong thay line duoi thanh truoc"));
    printEyes();
    Serial.println();
    return;
  }
  unsigned long now = millis();
  startL = encSnapL();
  startR = encSnapR();
  prL = startL.count;
  prR = startR.count;
  runStartMs = lastCtrlMs = lastPrintMs = lastSeenMs = prMs = now;
  driving = false;
  seenCnt = lostCnt = 0;
  curPos = lastPos = prevErr = pos;
  curL = curR = 0;
  motorsOff();
  lfState = LF_RUNNING;
  Serial.print(F("[LF] SAN SANG | mat hop le "));
  Serial.print(validCount());
  Serial.print(F("/8 | PWM nen "));
  Serial.print(LF_BASE_PWM);
  Serial.print(F(" (toi da "));
  Serial.print(LF_MAX_PWM);
  Serial.print(F(") KP="));
  Serial.print(LF_KP, 1);
  Serial.print(F(" KD="));
  Serial.print(LF_KD, 1);
  Serial.print(F(" | toi da "));
  Serial.print((LF_TEST_MODE ? LF_TEST_MAX_RUN_MS : LF_MAX_RUN_MS) / 1000);
  Serial.println(LF_TEST_MODE ? F(" s | CHE DO THU: thay line -> quay, khong thay -> dung cho. D37 / S de dung.")
                              : F(" s. D37 / S de dung."));
  Serial.print(F("[LF] Luc nhan:"));
  Serial.print(seen ? F(" THAY LINE") : F(" chua thay line"));
  printEyes();
  Serial.println(F("   (* = mat thay den, x = mat bi loai)"));
}

static uint8_t clampPwm(float v) {
  if (v < 0) return 0;
  if (v > LF_MAX_PWM) return LF_MAX_PWM;
  return (uint8_t)(v + 0.5f);
}

static void updateRun(unsigned long now) {
  if (now - runStartMs >= (LF_TEST_MODE ? LF_TEST_MAX_RUN_MS : LF_MAX_RUN_MS)) {
    finishRun(F("het thoi gian toi da"));
    return;
  }
  if (now - lastCtrlMs < LF_PERIOD_MS) return;
  lastCtrlMs = now;

  float pos = 0;
  bool seen = readLine(pos);
  if (seen) { lostCnt = 0; if (seenCnt < 255) seenCnt++; }
  else      { seenCnt = 0; if (lostCnt < 255) lostCnt++; }
  if (seen) {
    curPos = lastPos = pos;
    lastSeenMs = now;
  }

  if (!driving && seenCnt >= LF_CONFIRM) {
    driving = true;
    prevErr = curPos;
    driveStartMs = winMs = now;
    winL = encSnapL().count;
    winR = encSnapR().count;
    Serial.print(F("[LF] THAY LINE -> 2 BANH QUAY | vi tri="));
    Serial.print(curPos, 2);
    printEyes();
    Serial.println();
  } else if (driving && !seen) {
    if (LF_TEST_MODE) {
      if (lostCnt >= LF_CONFIRM) {
        driving = false;
        curL = curR = 0;
        motorsOff();
        Serial.print(F("[LF] MAT LINE -> 2 BANH DUNG, cho line"));
        printEyes();
        Serial.println();
      }
    } else {
      if (now - lastSeenMs >= LF_LOST_MS) { finishRun(F("mat line")); return; }
      // Vua mat line: lech nhieu -> quay manh ve phia vua thay; dang o giua -> di thang
      if (lastPos < -0.5f)     curPos = -3.5f;
      else if (lastPos > 0.5f) curPos = 3.5f;
      else                     curPos = 0.0f;
    }
  }

  if (driving) {
    // PD: line lech TRAI (pos < 0) -> banh trai cham, banh phai nhanh -> re trai
    float err = curPos;
    float corr = LF_KP * err + LF_KD * (err - prevErr);
    prevErr = err;
    curL = clampPwm(LF_BASE_PWM + corr);
    curR = clampPwm(LF_BASE_PWM - corr);
    if (!motorDriveLR(curL, curR)) { finishRun(F("driver: chan bi khoa bao ve")); return; }
    if (!motorDriveCheck())        { finishRun(F("driver: chan IN doc lai sai (chap / qua tai)")); return; }

    if (now - driveStartMs >= LF_STALL_CHECK_MS && now - winMs >= LF_STALL_WINDOW_MS) {
      EncSnap l = encSnapL(), r = encSnapR();
      long moved = labs(l.count - winL) + labs(r.count - winR);
      winL = l.count;
      winR = r.count;
      winMs = now;
      if (moved < LF_STALL_MIN_COUNTS) { finishRun(F("encoder: banh khong quay (ket / mat nguon 12V?)")); return; }
    }
  }

  if (now - lastPrintMs >= LF_PRINT_MS) {
    EncSnap l = encSnapL(), r = encSnapR();
    float dt = (now - prMs) / 1000.0f;
    long vL = dt > 0 ? (long)((l.count - prL) / dt) : 0;
    long vR = dt > 0 ? (long)((r.count - prR) / dt) : 0;
    prL = l.count;
    prR = r.count;
    prMs = now;
    lastPrintMs = now;
    Serial.print(F("[LF] t="));
    Serial.print(now - runStartMs);
    if (driving) {
      Serial.print(F(" QUAY vi tri="));
      Serial.print(curPos, 2);
      if (!seen) Serial.print(F("(mat)"));
    } else {
      Serial.print(F(" DUNG cho line"));
    }
    Serial.print(F(" | PWM T="));
    Serial.print(curL);
    Serial.print(F(" P="));
    Serial.print(curR);
    Serial.print(F(" | v T="));
    Serial.print(vL);
    Serial.print(F(" P="));
    Serial.print(vR);
    Serial.print(F(" xung/s"));
    printEyes();
    Serial.println();
  }
}

// ---------------- Giao dien ----------------
bool lfRunning() { return lfState == LF_RUNNING; }
bool lfBusy()    { return lfState != LF_IDLE; }

void lfStop(const __FlashStringHelper *reason) {
  whitePending = false;
  if (lfState == LF_CAL_BLACK || lfState == LF_CAL_WHITE) {
    lfState = LF_IDLE;
    Serial.print(F("[LF CAL] HUY ("));
    Serial.print(reason);
    Serial.println(F(") -> giu hieu chuan cu"));
  } else if (lfState == LF_RUNNING) {
    finishRun(reason);
  }
}

void lfUpdate(unsigned long now) {
  // loop() lay 'now' TRUOC khi xu ly nut; lfStart/lfCalibrateStart ghi moc bang millis() moi hon
  // -> now - moc bi tran (4294967295 ms) -> ket thuc ngay. Luon dung millis() moi o day.
  (void)now;
  now = millis();
  if (lfState == LF_CAL_BLACK || lfState == LF_CAL_WHITE) updateCalibration(now);
  else if (lfState == LF_RUNNING) updateRun(now);
}

void lfPrintStatus() {
  printCalTable();
  if ((cal.flags & HAS_BOTH) == HAS_BOTH && validCount() > 0 && lfState == LF_IDLE) {
    primeFilter();
    float pos = 0;
    bool seen = currentPos(pos);
    Serial.print(F("[LF] Hien tai: "));
    if (seen) { Serial.print(F("THAY line, vi tri=")); Serial.print(pos, 2); }
    else Serial.print(F("KHONG thay line"));
    printEyes();
    Serial.println(F("   (* = thay den, x = loai)"));
  }
  Serial.print(F("[LF] Trang thai: "));
  if (lfState == LF_RUNNING) Serial.println(driving ? F("DANG CHAY (banh quay)") : F("DANG CHAY (dung cho line)"));
  else if (lfState == LF_CAL_BLACK) Serial.println(F("DANG LAY MAU DEN"));
  else if (lfState == LF_CAL_WHITE) Serial.println(F("DANG LAY MAU TRANG"));
  else if (lfCalNextIsWhite()) Serial.println(F("DUNG - cho buoc TRANG (nhan D36)"));
  else Serial.println(F("DUNG"));
}
