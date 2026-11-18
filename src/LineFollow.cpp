#include "LineFollow.h"
#include <EEPROM.h>
#include <stddef.h>
#include "config.h"
#include "LineSensor.h"
#include "Motor.h"
#include "Encoder.h"

// ============================================================================
// BAM LINE BANG THANH TRUOC
// ============================================================================
enum LfState : uint8_t { LF_IDLE, LF_CALIBRATING, LF_RUNNING };
static LfState lfState = LF_IDLE;

// Hieu chuan trang / den tung mat
struct LfCal {
  bool    valid;
  int16_t white[EYES_PER_LINE];   // MAX khi keo qua nen trang
  int16_t black[EYES_PER_LINE];   // MIN khi keo qua vach den
};
static LfCal cal;
static bool calFromEeprom = false;

// Dang hieu chuan
static unsigned long calStartMs = 0;
static uint16_t calSamples = 0;
static int16_t calMin[EYES_PER_LINE], calMax[EYES_PER_LINE];

// Dang chay
static unsigned long runStartMs = 0, lastCtrlMs = 0, lastPrintMs = 0, lastSeenMs = 0, winMs = 0;
static float lastPos = 0, prevErr = 0, curPos = 0, curMaxD = 0;
static uint8_t curL = 0, curR = 0;
static bool curSeen = false;
static EncSnap startL, startR;
static long winL = 0, winR = 0;

// Che do thu: muc nen tung mat (doc luc nhan chay, robot tren nen trang)
static float   whiteRef[EYES_PER_LINE], filt[EYES_PER_LINE];
static int16_t lastDrop[EYES_PER_LINE];
static bool    testDriving = false;      // Dang thay line -> banh dang quay
static uint8_t testSeenCnt = 0, testLostCnt = 0;
static unsigned long driveStartMs = 0;

// ---------------- EEPROM ----------------
struct StoredCal {
  uint16_t magic;
  uint8_t  version;
  uint8_t  eyes;
  int16_t  white[EYES_PER_LINE];
  int16_t  black[EYES_PER_LINE];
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

static bool calIsUsable(const int16_t white[], const int16_t black[]) {
  for (uint8_t i = 0; i < EYES_PER_LINE; i++) {
    if (white[i] - black[i] < LF_MIN_CONTRAST) return false;
    if (black[i] < 0 || white[i] > 1023) return false;
  }
  return true;
}

static void saveCal() {
  StoredCal s;
  memset(&s, 0, sizeof(s));
  s.magic = EEPROM_LF_MAGIC;
  s.version = EEPROM_LF_VERSION;
  s.eyes = EYES_PER_LINE;
  for (uint8_t i = 0; i < EYES_PER_LINE; i++) {
    s.white[i] = cal.white[i];
    s.black[i] = cal.black[i];
  }
  s.check = fletcher16((const uint8_t *)&s, offsetof(StoredCal, check));
  EEPROM.put(EEPROM_LF_ADDR, s);
}

// 0 = chua co, 1 = nap OK, 2 = loi
static uint8_t loadCal() {
  StoredCal s;
  EEPROM.get(EEPROM_LF_ADDR, s);
  if (s.magic != EEPROM_LF_MAGIC) return 0;
  if (s.version != EEPROM_LF_VERSION || s.eyes != EYES_PER_LINE) return 2;
  if (s.check != fletcher16((const uint8_t *)&s, offsetof(StoredCal, check))) return 2;
  if (!calIsUsable(s.white, s.black)) return 2;
  for (uint8_t i = 0; i < EYES_PER_LINE; i++) {
    cal.white[i] = s.white[i];
    cal.black[i] = s.black[i];
  }
  cal.valid = true;
  calFromEeprom = true;
  return 1;
}

void lfLoadSaved() {
  uint8_t r = loadCal();
  Serial.print(F("[EEPROM] Hieu chuan bam line (thanh TRUOC): "));
  if (r == 1)      Serial.println(F("DA NAP"));
  else if (r == 0) Serial.println(F("chua co -> nhan nut hieu chuan"));
  else             Serial.println(F("du lieu loi -> bo qua, hieu chuan lai"));
}

// ---------------- Vi tri line ----------------
// Tra ve true neu thay line; pos: -3.5 (S1, trai) .. +3.5 (S8, phai)
static bool readLinePosition(float &pos, float &maxD) {
  int raw[EYES_PER_LINE];
  lineReadBar(true, raw);
  float sum = 0, wsum = 0;
  maxD = 0;
  for (uint8_t i = 0; i < EYES_PER_LINE; i++) {
    float span = cal.white[i] - cal.black[i];
    float d = (cal.white[i] - raw[i]) / span;          // 0 = trang, 1 = den
    if (d < 0) d = 0;
    if (d > 1) d = 1;
    if (d > maxD) maxD = d;
    if (d < LF_NOISE) d = 0;
    sum += d;
    wsum += d * (i - 3.5f);
  }
  if (maxD < LF_DETECT || sum <= 0) return false;
  pos = wsum / sum;
  return true;
}

// Che do thu: muc TRANG tham chieu = max(hieu chuan EEPROM, so doc luc nhan nut). Tang them khi chay.
static void testCaptureBaseline() {
  long sum[EYES_PER_LINE];
  for (uint8_t i = 0; i < EYES_PER_LINE; i++) sum[i] = 0;
  int raw[EYES_PER_LINE];
  for (uint8_t n = 0; n < LF_TEST_BASE_READS; n++) {
    lineReadBar(true, raw);
    for (uint8_t i = 0; i < EYES_PER_LINE; i++) sum[i] += raw[i];
  }
  Serial.println(F("[LF] MUC TRANG tham chieu tung mat (max cua: hieu chuan EEPROM, doc luc nhan nut):"));
  for (uint8_t i = 0; i < EYES_PER_LINE; i++) {
    int now = (int)(sum[i] / LF_TEST_BASE_READS);
    int ref = now;
    if (cal.valid && cal.white[i] > ref) ref = cal.white[i];
    whiteRef[i] = (float)ref;
    filt[i] = (float)now;
    Serial.print(F("  S"));
    Serial.print(i + 1);
    Serial.print(F(": dang doc="));
    Serial.print(now);
    Serial.print(F(" trang="));
    Serial.print(ref);
    if (LF_TEST_IGNORE & (1 << i)) Serial.print(F("  (BO QUA - nhieu)"));
    Serial.println();
  }
}

static int testThreshold(uint8_t i) {
  int thr = (int)(whiteRef[i] * LF_TEST_DROP_PCT / 100.0f);
  return thr < LF_TEST_DROP_MIN ? LF_TEST_DROP_MIN : thr;
}

// Che do thu: mat nao tut >= nguong so voi muc trang -> thay line. pos = trung binh co trong so.
static bool testReadLine(float &pos) {
  int raw[EYES_PER_LINE];
  lineReadBar(true, raw);
  float sum = 0, wsum = 0;
  for (uint8_t i = 0; i < EYES_PER_LINE; i++) {
    filt[i] += LF_TEST_EMA * (raw[i] - filt[i]);
    if (filt[i] > whiteRef[i]) whiteRef[i] = filt[i];          // Gap trang hon -> nang muc trang
    int drop = (int)(whiteRef[i] - filt[i]);
    lastDrop[i] = (int16_t)drop;
    if (LF_TEST_IGNORE & (1 << i)) continue;
    int thr = testThreshold(i);
    if (drop >= thr) {
      float w = (float)drop / thr;
      sum += w;
      wsum += w * (i - 3.5f);
    }
  }
  if (sum <= 0) return false;
  pos = wsum / sum;
  return true;
}

static void printDrops() {
  Serial.print(F(" | tut:"));
  for (uint8_t i = 0; i < EYES_PER_LINE; i++) {
    Serial.print(' ');
    if (LF_TEST_IGNORE & (1 << i)) { Serial.print('-'); continue; }
    Serial.print(lastDrop[i]);
    if (lastDrop[i] >= testThreshold(i)) Serial.print('*');
  }
}

// ---------------- Hieu chuan ----------------
void lfCalibrateStart() {
  for (uint8_t i = 0; i < EYES_PER_LINE; i++) {
    calMin[i] = 1023;
    calMax[i] = 0;
  }
  calSamples = 0;
  calStartMs = millis();
  lfState = LF_CALIBRATING;
  Serial.print(F("[LF CAL] START "));
  Serial.print(LF_CAL_MS);
  Serial.println(F(" ms - KEO THANH TRUOC QUA LAI NGANG VACH DEN (moi mat phai thay ca trang va den). Dong co dung."));
}

static void finishCalibration(unsigned long now) {
  lfState = LF_IDLE;
  Serial.print(F("[LF CAL] So lan doc = "));
  Serial.print(calSamples);
  Serial.print(F(" trong "));
  Serial.print(now - calStartMs);
  Serial.println(F(" ms"));
  bool ok = calSamples > 0;
  for (uint8_t i = 0; i < EYES_PER_LINE; i++) {
    int contrast = calMax[i] - calMin[i];
    Serial.print(F("[LF CAL] S"));
    Serial.print(i + 1);
    Serial.print(F(": trang(max)="));
    Serial.print(calMax[i]);
    Serial.print(F(" den(min)="));
    Serial.print(calMin[i]);
    Serial.print(F(" chenh="));
    Serial.print(contrast);
    if (contrast < LF_MIN_CONTRAST) {
      Serial.print(F("  <- CHUA THAY DU TRANG/DEN (can >= "));
      Serial.print(LF_MIN_CONTRAST);
      Serial.print(')');
      ok = false;
    }
    Serial.println();
  }
  if (!ok && LF_TEST_MODE && calSamples > 0) {
    // Che do thu: van chap nhan, noi rong mat yeu de phep chia chuan hoa khong vo nghia
    Serial.println(F("[LF CAL] CHE DO THU: chap nhan tam hieu chuan yeu (mat yeu duoc noi khoang trang/den)."));
    for (uint8_t i = 0; i < EYES_PER_LINE; i++) {
      if (calMax[i] - calMin[i] < LF_MIN_CONTRAST) {
        int mid = (calMax[i] + calMin[i]) / 2;
        int lo = mid - LF_MIN_CONTRAST / 2;
        if (lo < 0) lo = 0;
        if (lo + LF_MIN_CONTRAST > 1023) lo = 1023 - LF_MIN_CONTRAST;
        calMin[i] = lo;
        calMax[i] = lo + LF_MIN_CONTRAST;
      }
    }
    ok = true;
  }
  if (ok) {
    for (uint8_t i = 0; i < EYES_PER_LINE; i++) {
      cal.white[i] = calMax[i];
      cal.black[i] = calMin[i];
    }
    cal.valid = true;
    saveCal();
    bool reread = loadCal() == 1;
    calFromEeprom = false;
    Serial.print(F("[LF CAL] VALID -> da luu EEPROM (doc lai: "));
    Serial.println(reread ? F("OK). Nhan nut chay de bam line.") : F("LOI!)"));
  } else {
    Serial.println(cal.valid ? F("[LF CAL] INVALID -> GIU hieu chuan cu. Keo qua vach den nhieu hon roi thu lai.")
                             : F("[LF CAL] INVALID -> chua co hieu chuan. Keo qua vach den nhieu hon roi thu lai."));
  }
}

static void updateCalibration(unsigned long now) {
  if (now - calStartMs >= LF_CAL_MS) {
    finishCalibration(now);
    return;
  }
  int raw[EYES_PER_LINE];
  lineReadBar(true, raw);
  for (uint8_t i = 0; i < EYES_PER_LINE; i++) {
    if (raw[i] < calMin[i]) calMin[i] = raw[i];
    if (raw[i] > calMax[i]) calMax[i] = raw[i];
  }
  if (calSamples < 65535) calSamples++;
}

// ---------------- Chay bam line ----------------
static void finishRun(const __FlashStringHelper *reason) {
  motorsOff();
  lfState = LF_IDLE;
  EncSnap l = encSnapL(), r = encSnapR();
  Serial.print(F("[LF] DUNG ("));
  Serial.print(reason);
  Serial.print(F(") sau "));
  Serial.print(millis() - runStartMs);
  Serial.print(F(" ms | xung TRAI="));
  Serial.print(l.count - startL.count);
  Serial.print(F(" PHAI="));
  Serial.println(r.count - startR.count);
}

void lfStart() {
  if (LF_TEST_MODE) {
    if (sideFault(true) || sideFault(false)) {
      Serial.println(F("[LF] TU CHOI: chan driver dang bi khoa bao ve (xem G)."));
      return;
    }
    testCaptureBaseline();
    unsigned long now = millis();
    startL = encSnapL();
    startR = encSnapR();
    runStartMs = lastCtrlMs = lastPrintMs = now;
    testDriving = false;
    testSeenCnt = testLostCnt = 0;
    prevErr = 0;
    curL = curR = 0;
    motorsOff();
    lfState = LF_RUNNING;
    Serial.print(F("[LF] SAN SANG (CHE DO THU): banh DUNG, cho LINE DEN duoi thanh truoc -> banh quay. Toi da "));
    Serial.print(LF_TEST_MAX_RUN_MS / 1000);
    Serial.println(F(" s. Nhan nut chay / go S de dung."));
    return;
  }
  if (!cal.valid) {
    if (!LF_TEST_MODE) {
      Serial.println(F("[LF] Chua co hieu chuan hop le -> nhan nut hieu chuan (D36) truoc. Dong co dung."));
      return;
    }
    for (uint8_t i = 0; i < EYES_PER_LINE; i++) {
      cal.white[i] = LF_TEST_WHITE;
      cal.black[i] = LF_TEST_BLACK;
    }
    cal.valid = true;
    calFromEeprom = false;
    Serial.println(F("[LF] CHE DO THU: chua hieu chuan -> dung mac dinh trang 800 / den 100 (khong luu)."));
  }
  if (sideFault(true) || sideFault(false)) {
    Serial.println(F("[LF] TU CHOI: chan driver dang bi khoa bao ve (xem G)."));
    return;
  }
  float pos, maxD;
  if (!readLinePosition(pos, maxD)) {
    if (!LF_TEST_MODE) {
      Serial.print(F("[LF] TU CHOI: khong thay line duoi thanh truoc (do den lon nhat = "));
      Serial.print(maxD, 2);
      Serial.println(F("). Dat robot len line roi nhan lai."));
      return;
    }
    pos = 0;
    Serial.println(F("[LF] CHE DO THU: khong thay line -> van chay, di thang."));
  }
  unsigned long now = millis();
  startL = encSnapL();
  startR = encSnapR();
  winL = startL.count;
  winR = startR.count;
  runStartMs = lastCtrlMs = lastPrintMs = lastSeenMs = winMs = now;
  lastPos = prevErr = pos;
  lfState = LF_RUNNING;
  Serial.print(F("[LF] CHAY bam line | PWM nen "));
  Serial.print(LF_BASE_PWM);
  Serial.print(F(" (toi da "));
  Serial.print(LF_MAX_PWM);
  Serial.print(F(") | KP="));
  Serial.print(LF_KP, 1);
  Serial.print(F(" KD="));
  Serial.print(LF_KD, 1);
  Serial.print(F(" | toi da "));
  Serial.print((LF_TEST_MODE ? LF_TEST_MAX_RUN_MS : LF_MAX_RUN_MS) / 1000);
  Serial.print(F(" s"));
  Serial.println(LF_TEST_MODE ? F(" | CHE DO THU (mat line -> di thang). Nhan nut chay / go S de dung.")
                              : F(". Nhan nut chay / go S de dung."));
}

static uint8_t clampPwm(float v) {
  if (v < 0) return 0;
  if (v > LF_MAX_PWM) return LF_MAX_PWM;
  return (uint8_t)(v + 0.5f);
}

// Che do thu: thay line den -> quay (bam line); khong thay -> dung cho
static void updateTestRun(unsigned long now) {
  float pos = 0;
  bool seen = testReadLine(pos);

  if (seen) { testLostCnt = 0; if (testSeenCnt < 255) testSeenCnt++; }
  else      { testSeenCnt = 0; if (testLostCnt < 255) testLostCnt++; }

  if (!testDriving && testSeenCnt >= LF_TEST_CONFIRM) {
    testDriving = true;
    prevErr = pos;
    driveStartMs = winMs = now;
    winL = encSnapL().count;
    winR = encSnapR().count;
    Serial.print(F("[LF] THAY LINE DEN -> BANH QUAY | vi tri="));
    Serial.print(pos, 2);
    printDrops();
    Serial.println();
  } else if (testDriving && testLostCnt >= LF_TEST_CONFIRM) {
    testDriving = false;
    curL = curR = 0;
    motorsOff();
    Serial.print(F("[LF] MAT LINE -> BANH DUNG, cho line"));
    printDrops();
    Serial.println();
  }

  if (testDriving) {
    if (seen) curPos = pos;                        // Chu ky nhieu le (chua du CONFIRM) -> giu vi tri cu
    float err = curPos;
    float corr = LF_KP * err + LF_KD * (err - prevErr);
    prevErr = err;
    curL = clampPwm(LF_BASE_PWM + corr);
    curR = clampPwm(LF_BASE_PWM - corr);
    if (!motorDriveLR(curL, curR)) { finishRun(F("driver: chan bi khoa bao ve")); return; }
    if (!motorDriveCheck())        { finishRun(F("driver: chan IN doc lai sai")); return; }

    if (now - driveStartMs >= LF_STALL_CHECK_MS && now - winMs >= LF_STALL_WINDOW_MS) {
      EncSnap l = encSnapL(), r = encSnapR();
      long moved = labs(l.count - winL) + labs(r.count - winR);
      winL = l.count;
      winR = r.count;
      winMs = now;
      if (moved < LF_STALL_MIN_COUNTS) { finishRun(F("banh khong quay (ket / mat nguon 12V?)")); return; }
    }
  }

  if (now - lastPrintMs >= LF_PRINT_MS) {
    lastPrintMs = now;
    Serial.print(F("[LF] t="));
    Serial.print(now - runStartMs);
    if (testDriving) {
      Serial.print(F(" QUAY vi tri="));
      Serial.print(curPos, 2);
      Serial.print(F(" PWM T="));
      Serial.print(curL);
      Serial.print(F(" P="));
      Serial.print(curR);
    } else {
      Serial.print(F(" DUNG cho line"));
    }
    printDrops();
    Serial.println();
  }
}

static void updateRun(unsigned long now) {
  if (now - runStartMs >= (LF_TEST_MODE ? LF_TEST_MAX_RUN_MS : LF_MAX_RUN_MS)) {
    finishRun(F("het thoi gian toi da"));
    return;
  }
  if (now - lastCtrlMs < LF_PERIOD_MS) return;
  lastCtrlMs = now;
  if (LF_TEST_MODE) { updateTestRun(now); return; }

  float pos, maxD;
  bool seen = readLinePosition(pos, maxD);
  curSeen = seen;
  curMaxD = maxD;
  if (seen) {
    lastPos = pos;
    lastSeenMs = now;
  } else if (LF_TEST_MODE) {
    pos = 0.0f;                                         // Che do thu: khong thay line -> di thang
  } else {
    if (now - lastSeenMs >= LF_LOST_MS) { finishRun(F("mat line")); return; }
    // Vua mat line: lech nhieu -> quay manh ve phia vua thay; dang o giua -> di thang (qua doan dut)
    if (lastPos < -0.5f)      pos = -3.5f;
    else if (lastPos > 0.5f)  pos = 3.5f;
    else                      pos = 0.0f;
  }
  curPos = pos;

  // PD: line lech TRAI (pos < 0) -> banh trai cham lai, banh phai nhanh len -> robot re trai
  float err = pos;
  float corr = LF_KP * err + LF_KD * (err - prevErr);
  prevErr = err;
  curL = clampPwm(LF_BASE_PWM + corr);
  curR = clampPwm(LF_BASE_PWM - corr);
  if (!motorDriveLR(curL, curR)) { finishRun(F("driver: chan bi khoa bao ve")); return; }
  if (!motorDriveCheck())        { finishRun(F("driver: chan IN doc lai sai")); return; }

  // Banh co quay khong (ket / mat nguon 12 V)
  if (now - runStartMs >= LF_STALL_CHECK_MS && now - winMs >= LF_STALL_WINDOW_MS) {
    EncSnap l = encSnapL(), r = encSnapR();
    long moved = labs(l.count - winL) + labs(r.count - winR);
    winL = l.count;
    winR = r.count;
    winMs = now;
    if (moved < LF_STALL_MIN_COUNTS) { finishRun(F("banh khong quay (ket / mat nguon 12V?)")); return; }
  }

  if (now - lastPrintMs >= LF_PRINT_MS) {
    lastPrintMs = now;
    Serial.print(F("[LF] t="));
    Serial.print(now - runStartMs);
    Serial.print(F(" vi tri="));
    Serial.print(pos, 2);
    Serial.print(seen ? F("") : F(" (MAT LINE)"));
    Serial.print(F(" | PWM T="));
    Serial.print(curL);
    Serial.print(F(" P="));
    Serial.println(curR);
  }
}

// ---------------- Giao dien ----------------
bool lfRunning() { return lfState == LF_RUNNING; }
bool lfBusy()    { return lfState != LF_IDLE; }

void lfStop(const __FlashStringHelper *reason) {
  if (lfState == LF_CALIBRATING) {
    lfState = LF_IDLE;
    Serial.print(F("[LF CAL] HUY ("));
    Serial.print(reason);
    Serial.println(cal.valid ? F(") -> giu hieu chuan cu") : F(")"));
  } else if (lfState == LF_RUNNING) {
    finishRun(reason);
  }
}

void lfUpdate(unsigned long now) {
  // loop() lay 'now' TRUOC khi xu ly nut; lfStart/lfCalibrateStart ghi moc thoi gian bang millis() moi hon
  // -> now - moc bi tran (4294967295 ms) -> ket thuc ngay. Luon dung millis() moi o day.
  (void)now;
  now = millis();
  if (lfState == LF_CALIBRATING) updateCalibration(now);
  else if (lfState == LF_RUNNING) updateRun(now);
}

void lfPrintStatus() {
  Serial.print(F("[LF] Hieu chuan: "));
  if (!cal.valid) {
    Serial.println(F("CHUA CO"));
  } else {
    Serial.println(calFromEeprom ? F("nap tu EEPROM") : F("vua hieu chuan (da luu EEPROM)"));
    for (uint8_t i = 0; i < EYES_PER_LINE; i++) {
      Serial.print(F("   S"));
      Serial.print(i + 1);
      Serial.print(F(": trang="));
      Serial.print(cal.white[i]);
      Serial.print(F(" den="));
      Serial.println(cal.black[i]);
    }
    float pos, maxD;
    bool seen = readLinePosition(pos, maxD);
    Serial.print(F("[LF] Hien tai: "));
    if (seen) {
      Serial.print(F("THAY line, vi tri = "));
      Serial.print(pos, 2);
      Serial.println(F(" (-3.5 = S1 trai .. +3.5 = S8 phai)"));
    } else {
      Serial.print(F("KHONG thay line (do den lon nhat = "));
      Serial.print(maxD, 2);
      Serial.println(')');
    }
  }
  Serial.print(F("[LF] Trang thai: "));
  Serial.println(lfState == LF_RUNNING ? F("DANG CHAY") : (lfState == LF_CALIBRATING ? F("DANG HIEU CHUAN") : F("DUNG")));
}
