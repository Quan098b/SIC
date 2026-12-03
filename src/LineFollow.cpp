#include "LineFollow.h"
#include <EEPROM.h>
#include <math.h>
#include <stddef.h>
#include <string.h>
#include "config.h"
#include "LineSensor.h"
#include "Motor.h"
#include "Encoder.h"
#include "Obstacle.h"
#include "ServoArm.h"
#include "Sonar.h"
#include "R1Link.h"

// ============================================================================
// BAM LINE BANG THANH TRUOC
//   Hieu chuan 2 buoc (D48): DEN roi TRANG, moi buoc lay trung binh + lech chuan LF_CAL_MS.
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
static LfCal cals[2];                  // 0 = thanh TRUOC, 1 = thanh SAU
static uint8_t validMasks[2] = {0, 0}; // Bit i = mat S(i+1) hop le (tinh lai sau moi lan nap / hieu chuan)
static uint8_t activeBar = 0;          // Thanh dung de bam line: 0 = TRUOC (tien), 1 = SAU (lui, chi nut D42)
static bool backupPhase = false;       // Dang lui thang dau luot chay, cho thanh TRUOC thay line
static bool fwdStartPhase = false;     // NUT 6: dang TIEN thang ra khoi o, cho mat giua thanh TRUOC thay line
static uint8_t oppFwdStage = 0;        // NUT 6: 0 = khong, 1 = TIEN toi DIEM 2 doi thu, 2 = LUI ve DIEM 1 doi thu
static bool turnPhase = false;         // Sau khi lui: cua PHAI toi khi 1 trong 4 mat giua thay line
// Tim lai line khi mat line luc dang bam
static bool searchPhase = false;
static uint8_t searchStage = 0;        // 0 = di thang (line mat o giua), 1 = xoay huong dau, 2 = quet nguoc
static bool searchRight = true;        // Huong xoay hien tai (theo THAN xe)
static unsigned long searchStageMs = 0, searchStartMs = 0;
static unsigned long turnStartMs = 0;
static uint8_t midCnt = 0;
static unsigned long backupStartMs = 0;
static long bkStart[2] = {0, 0};      // Encoder luc bat dau lui (dong bo tong xung)
static bool driveFwd = true;           // Chieu 2 banh hien tai (cho vong toc do: lui -> dao dau encoder)
static uint8_t calBar = 0;             // Thanh dang lay mau


// Dang lay mau
static unsigned long calStartMs = 0;
static uint16_t calN = 0;
static uint32_t calSum[EYES_PER_LINE], calSumSq[EYES_PER_LINE];
static int16_t calMin[EYES_PER_LINE], calMax[EYES_PER_LINE];
static bool whitePending = false;      // Vua xong buoc DEN -> lan nhan nut cung thanh tiep la buoc TRANG
static uint8_t whitePendingBar = 0;
static unsigned long whitePendingMs = 0;

// Dang chay
static unsigned long runStartMs = 0, lastCtrlMs = 0, lastPrintMs = 0, lastSeenMs = 0;
static unsigned long driveStartMs = 0, winMs = 0, prMs = 0;
static float filt[EYES_PER_LINE];
static bool eyeOn[EYES_PER_LINE];
static int lastRaw[EYES_PER_LINE];
static float curPos = 0, lastPos = 0;
// PID
static float prevErr = 0, dFilt = 0, iTerm = 0;     // iTerm da nhan KI (don vi PWM)
static float pidP = 0, pidI = 0, pidD = 0;
static unsigned long lastPidMs = 0;
static void pidReset(float err, unsigned long now);
static void wheelReset(unsigned long now);
// He so PID theo che do bam line: PWM (LF_FOLLOW_PWM_MODE) hoac toc do (xung/s)
// Chinh duoc luc chay bang lenh Serial KP<so> / KI<so> / KD<so> / V<pwm> (chi RAM, mat khi reset)
static float PID_KP   = LF_FOLLOW_PWM_MODE ? LF_PWM_KP : LF_KP;
static float PID_KI   = LF_FOLLOW_PWM_MODE ? LF_PWM_KI : LF_KI;
static float PID_KD   = LF_FOLLOW_PWM_MODE ? LF_PWM_KD : LF_KD;
static uint8_t followPwm = LF_FOLLOW_PWM;
static float curveSlow = LF_CURVE_SLOW;       // Lenh KC<so>
static unsigned long rampStartMs = 0;         // Moc bat dau bam line (tang toc tu tu)
static const float PID_IMAX = LF_FOLLOW_PWM_MODE ? LF_PWM_I_MAX : LF_I_MAX;
static const float PID_LIM  = LF_FOLLOW_PWM_MODE
    ? ((PWM_MAX_DRIVE - LF_FOLLOW_PWM) < LF_FOLLOW_PWM ? (float)(PWM_MAX_DRIVE - LF_FOLLOW_PWM) : (float)LF_FOLLOW_PWM)
    : ((LF_MAX_SPEED - LF_BASE_SPEED) < LF_BASE_SPEED ? (LF_MAX_SPEED - LF_BASE_SPEED) : LF_BASE_SPEED);

static void syncReset(unsigned long now, uint8_t leadPwm);
static uint8_t curL = 0, curR = 0;
// Vong toc do tung banh (0 = TRAI, 1 = PHAI)
static float curBaseSpd = 0, tgt[2] = {0, 0}, spd[2] = {0, 0}, wheelI[2] = {0, 0};
static long  spdPrev[2] = {0, 0};
static unsigned long spdMs = 0, wheelMs = 0;
// Vat can (cam bien khoang cach)
static bool obstPausing = false;       // Dang dung truoc vat can (servo len / ve)
static bool obstArmed = true;          // false = dang bo qua vat can vua dung (chua qua no)
static unsigned long obstPauseMs = 0, obstClearSince = 0;
static long obstResumeL = 0, obstResumeR = 0;
static bool skipRearm = false;        // Vua BO QUA tru -> nhan tru tiep voi thoi gian thoang ngan (LF_SKIP_CLEAR_MS)
static uint8_t obstStops = 0;
// Sieu am: dung + khoa banh khi vat < SONAR_STOP_MM theo huong dang chay
static bool sonarHolding = false;
static unsigned long sonarHoldMs = 0;
static uint8_t sonarHoldMask = 0;      // Cam bien cua huong dang chay luc dung -> tiep tuc do de biet het vat
// Khoa banh (phanh nguoc + giu vi tri encoder)
static bool lockBraking = false;       // true = dang phanh nguoc; false = dang giu vi tri
static unsigned long lockT0 = 0, lockVMs = 0;
static long lockPrev[2] = {0, 0}, lockPos[2] = {0, 0}, lockHitPos[2] = {0, 0};
static float lockV[2] = {0, 0};        // Toc do CO DAU (+ tien) tung banh, xung/s
static unsigned long lockSettleMs = 0; // Bat dau dung yen trong vung chet (0 = chua)
static unsigned long holdStuckMs[2] = {0, 0}; // Da keo HET LUC ma banh khong nhuc nhich tu luc nay
static uint8_t holdBoost[2] = {0, 0};          // PWM cong them khi keo ve ma banh chua nhuc nhich
static long portOffset = LF_PORT_OFFSET_COUNTS;   // Lenh KO<so>
static long portOffsetRev = LF_PORT_OFFSET_REV_COUNTS;   // Lenh KB<so> (dung luc LUI)
static long lockExtra = 0;                     // Xung cong them vao cho giu (+ = tien) - chi khi dung o tru
static bool servoUp = false;           // Servo da len o vat can laser chua
static unsigned long servoUpMs = 0;    // Luc servo len (tram READY)
static bool portSnapValid = false;     // Da ghi muc GPIO6 cua R1 luc tram READY chua
static uint8_t portSnap = 1;
static bool portGrabPrev = false;     // R1 dang cam o chu ky truoc (bat canh GAP)
static uint8_t pingAt = 0;            // Con thoi: dang/vua o diem may (0 = chua toi diem nao)
static uint8_t pingNext = 1;          // Tru dung TIEP THEO se la diem may
static bool pingBeen2 = false;        // Da toi diem 2 it nhat 1 lan
static uint8_t pingSkip = 0;          // So tru con phai BO QUA (di diem 3: bo qua diem 2)
static const uint8_t PT_MAX = 8;
static bool pingKnown[PT_MAX] = {false};   // Da biet vi tri diem 1..7 (encoder, cho laser phat hien)
static long pingPos[PT_MAX] = {0};         // (L + R) / 2 tai cho laser thay tru
static uint8_t pointNo = 0;                // Dang / vua o diem may cua minh
static bool oppAttack = false;             // Da xong diem cuoi -> dang sang / dang o tru DOI THU
static bool oppIgnore = false;             // Dang LUI qua san minh: bo qua tru toi khi qua DIEM 1
static long oppIgnorePos = 0;              // (L + R) / 2 phai xuong duoi muc nay (da qua DIEM 1)
static unsigned long portPlacedMs = 0; // Luc thay R1 tha WIP (0 = chua)
// Moc sieu am phia truoc tai Load Port (bo qua vat dung yen nhu chinh hop Load Port)
static int16_t portBase[4] = {-1, -1, -1, -1};
static bool portBaseSet = false;
static unsigned long portBlockedMs = 0;  // Lan cuoi thay vat MOI phia truoc khi dang giu tram (0 = chua)
static void resumeFromSonar(unsigned long now);
static bool driving = false;
// Quay nhieu: dang lui sang doi thu / dung chan; homeIgnore = dang tien ve, bo qua tru doi thu toi moc
static bool annoyActive = false;
static bool ownSideLogged = false;     // Da bao "vao san minh" luot ve nay
static uint8_t blockPhase = 0;        // Phong toa: 0 chua gap, 1 dung o 50 cm, 2 dang nhich lai, 3 da sat (khoa)
static bool annoyRefSet = false;
static long annoyRefL = 0, annoyRefR = 0;   // Encoder luc bat dau LUI (moc nha)
static bool homeIgnore = false;
static bool annoyPostNear = false;          // Laser dang thay tru (luc lui) -> in 1 lan / tru
static uint8_t annoyPosts = 0;
static bool annoyEnabled = false;           // Luot nay dung che do quay nhieu (thanh SAU da lay mau)
static bool servedAny = false;              // Da dat xong it nhat 1 tru
static long lastServedNet = 0;              // Vi tri tru vua dat (xung tu moc nha, + = tien)
static bool annoyAligning = false;          // Dang TIEN bam line cho xe nam thang truoc khi lui
static long annoyAlignL = 0, annoyAlignR = 0;
static float circleFF = LF_CIRCLE_FF;       // Lenh KF<so>
// Ban do tru (xung tu moc, tang dan) - hoc trong luc chay
const uint8_t POST_MAX = 16;
static long postPos[POST_MAX];
static uint8_t postN = 0;
static uint8_t seenCnt = 0, lostCnt = 0;
static EncSnap startL, startR;
static long winL = 0, winR = 0, prL = 0, prR = 0;

// ---------------- Danh gia tung mat ----------------
static EyeErr evalEye(uint8_t bar, uint8_t i) {
  const LfCal &cal = cals[bar];
  if ((cal.flags & HAS_BOTH) != HAS_BOTH) return EYE_NO_DATA;
  int w = cal.white[i], b = cal.black[i];
  if ((w <= LF_ADC_RAIL_LO && b <= LF_ADC_RAIL_LO) || (w >= LF_ADC_RAIL_HI && b >= LF_ADC_RAIL_HI)) return EYE_RAIL;
  uint8_t sd = cal.whiteStd[i] > cal.blackStd[i] ? cal.whiteStd[i] : cal.blackStd[i];
  if (sd > LF_EYE_MAX_STD) return EYE_NOISY;
  int c = abs(w - b);
  if (c < LF_EYE_MIN_CONTRAST || c < LF_EYE_NOISE_RATIO * sd) return EYE_LOW_CONTRAST;
  return EYE_OK;
}

static void recomputeMask(uint8_t bar) {
  validMasks[bar] = 0;
  for (uint8_t i = 0; i < EYES_PER_LINE; i++) {
    if (evalEye(bar, i) == EYE_OK) validMasks[bar] |= (uint8_t)(1 << i);
  }
}

static bool rearRev = LF_REAR_EYES_REVERSED;   // Lenh KR: dao chieu PID thanh SAU (thu luc chay)

// Vi tri theo chi so mat (-3.5 = S1 .. +3.5 = S8) -> vi tri dieu khien (dao dau neu thanh lap nguoc)
static float outPos(float idxPos) {
  bool rev = (activeBar == 0) ? LF_EYES_REVERSED : rearRev;
  float p = rev ? -idxPos : idxPos;
  if (p < -3.5f) p = -3.5f;
  if (p > 3.5f)  p = 3.5f;
  return p;
}

static uint8_t validCount(uint8_t bar) {
  uint8_t n = 0;
  for (uint8_t i = 0; i < EYES_PER_LINE; i++) if (validMasks[bar] & (1 << i)) n++;
  return n;
}

static bool eyeValid(uint8_t i) { return validMasks[activeBar] & (1 << i); }

// Muc ADC tai do den chuan hoa d (0 = trang, 1 = den)
static int levelAt(uint8_t bar, uint8_t i, float d) {
  const LfCal &cal = cals[bar];
  return (int)(cal.white[i] + d * (cal.black[i] - cal.white[i]) + 0.5f);
}

static float eyeD(uint8_t i, float x) {
  const LfCal &cal = cals[activeBar];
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
static_assert((int)sizeof(StoredCal) <= EEPROM_LF_STRIDE, "Ban ghi hieu chuan line lon hon EEPROM_LF_STRIDE");
static_assert(EEPROM_LF_ADDR + 2 * EEPROM_LF_STRIDE <= 4096, "Vuot dung luong EEPROM Mega");
static int lfAddr(uint8_t bar) { return EEPROM_LF_ADDR + bar * EEPROM_LF_STRIDE; }

static uint16_t fletcher16(const uint8_t *data, size_t len) {
  uint16_t s1 = 0, s2 = 0;
  for (size_t i = 0; i < len; i++) {
    s1 = (s1 + data[i]) % 255;
    s2 = (s2 + s1) % 255;
  }
  return (uint16_t)((s2 << 8) | s1);
}

static void saveCal(uint8_t bar) {
  const LfCal &cal = cals[bar];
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
  EEPROM.put(lfAddr(bar), s);
}

// 0 = chua co, 1 = nap OK, 2 = loi checksum / du lieu, 3 = phien ban cu
static uint8_t loadCal(uint8_t bar) {
  LfCal &cal = cals[bar];
  StoredCal s;
  EEPROM.get(lfAddr(bar), s);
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
  recomputeMask(bar);
  return 1;
}

// ---------------- In bang hieu chuan ----------------
static const __FlashStringHelper *barLabel(uint8_t bar) {
  return bar == 0 ? F("TRUOC") : F("SAU");
}

static void printCalTable(uint8_t bar) {
  const LfCal &cal = cals[bar];
  Serial.print(F("[LF CAL] Thanh "));
  Serial.print(barLabel(bar));
  Serial.print(F(" - mau: DEN="));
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
    EyeErr e = evalEye(bar, i);
    if ((cal.flags & HAS_BOTH) == HAS_BOTH) {
      Serial.print(F(" chenh="));
      Serial.print(abs(cal.white[i] - cal.black[i]));
      if (e == EYE_OK) {
        Serial.print(F(" nguong BAT="));
        Serial.print(levelAt(bar, i, LF_ON));
        Serial.print(F(" TAT="));
        Serial.print(levelAt(bar, i, LF_OFF));
        if (cal.black[i] > cal.white[i]) Serial.print(F(" (den CAO hon trang)"));
      }
    }
    Serial.print(F(" -> "));
    Serial.println(eyeErrText(e));
  }
  if ((cal.flags & HAS_BOTH) == HAS_BOTH) {
    uint8_t n = validCount(bar);
    bool left = validMasks[bar] & 0x0F, right = validMasks[bar] & 0xF0;
    Serial.print(F("[LF CAL] Mat hop le: "));
    Serial.print(n);
    Serial.print(F("/8 (can >= "));
    Serial.print(LF_MIN_VALID_EYES);
    Serial.print(F(") -> "));
    if (n < LF_MIN_VALID_EYES) Serial.println(F("KHONG DU, CHUA CHO CHAY. Kiem tra do cao thanh (3-8 mm) / nguon, hieu chuan lai."));
    else if (!left || !right) Serial.println(F("DU nhung chi 1 nua thanh co mat hop le -> bam line kem, nen sua."));
    else Serial.println(bar == 0 ? F("DU, nhan D50 de chay.") : F("DU (thanh SAU: hien chua dung de bam line)."));
  }
}

void lfLoadSaved() {
  for (uint8_t bar = 0; bar < 2; bar++) {
    if (bar == 1 && !REAR_LINE_ENABLED) break;
    const LfCal &cal = cals[bar];
    uint8_t r = loadCal(bar);
    Serial.print(F("[EEPROM] Mau line "));
    Serial.print(barLabel(bar));
    Serial.print(F(": "));
    if (r == 1) {
      Serial.print(F("DA NAP (DEN="));
      Serial.print((cal.flags & HAS_BLACK) ? F("CO") : F("CHUA"));
      Serial.print(F(" TRANG="));
      Serial.print((cal.flags & HAS_WHITE) ? F("CO") : F("CHUA"));
      Serial.print(F(") | mat hop le "));
      Serial.print(validCount(bar));
      Serial.println(F("/8 (lenh M xem chi tiet)"));
    } else if (r == 0) {
      Serial.print(F("chua co -> nut D"));
      Serial.print(bar == 0 ? BUTTON_LEARN : BUTTON_LEARN_REAR);
      Serial.println(F(" tren vach DEN, roi lan nua tren nen TRANG"));
    } else if (r == 3) {
      Serial.println(F("phien ban cu (doi chan / dinh dang) -> lay mau lai"));
    } else {
      Serial.println(F("du lieu loi -> bo qua, lay mau lai"));
    }
  }
  Serial.print(F("[LF] Nut D50: LUI cho toi khi thanh TRUOC thay line (toi da "));
  Serial.print(LF_BACKUP_MAX_MS / 1000.0f, 1);
  Serial.println(F(" s) roi bam line (tien)."));
}

// ---------------- Hieu chuan ----------------
bool lfCalNextIsWhite(uint8_t bar) {
  return whitePending && whitePendingBar == bar && millis() - whitePendingMs < LF_CAL_WAIT_MS;
}

void lfCalibrateStart(uint8_t bar, bool whiteStep) {
  whitePending = false;
  calBar = bar;
  for (uint8_t i = 0; i < EYES_PER_LINE; i++) {
    calSum[i] = 0;
    calSumSq[i] = 0;
    calMin[i] = 1023;
    calMax[i] = 0;
  }
  calN = 0;
  calStartMs = millis();
  lfState = whiteStep ? LF_CAL_WHITE : LF_CAL_BLACK;
  Serial.print(F("[LF CAL] Thanh "));
  Serial.print(barLabel(bar));
  Serial.print(F(" BUOC "));
  Serial.print(whiteStep ? F("2/2 - TRANG: giu thanh YEN tren NEN TRANG ")
                         : F("1/2 - DEN: giu thanh YEN tren VACH DEN (che ca 8 mat) "));
  Serial.print(LF_CAL_MS);
  Serial.println(F(" ms. Dong co dung."));
}

static void finishCalStep(unsigned long now) {
  LfCal &cal = cals[calBar];
  bool white = (lfState == LF_CAL_WHITE);
  lfState = LF_IDLE;
  Serial.print(F("[LF CAL] Thanh "));
  Serial.print(barLabel(calBar));
  Serial.print(' ');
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
  recomputeMask(calBar);
  saveCal(calBar);
  StoredCal chk;
  EEPROM.get(lfAddr(calBar), chk);
  bool ok = chk.check == fletcher16((const uint8_t *)&chk, offsetof(StoredCal, check)) && chk.flags == cal.flags;
  Serial.print(F("[LF CAL] Da luu EEPROM (doc lai: "));
  Serial.print(ok ? F("OK") : F("LOI!"));
  Serial.println(')');
  if (!white) {
    whitePending = true;
    whitePendingBar = calBar;
    whitePendingMs = millis();
    Serial.print(F("[LF CAL] TIEP: dat thanh tren NEN TRANG roi nhan D"));
    Serial.print(calBar == 0 ? BUTTON_LEARN : BUTTON_LEARN_REAR);
    Serial.print(F(" trong "));
    Serial.print(LF_CAL_WAIT_MS / 1000);
    Serial.println(F(" s."));
  }
  // Chi in bang tong sau buoc TRANG: sau buoc DEN, mau trang (neu co) la cua lan cu -> bang de gay nham
  if (white && (cal.flags & HAS_BOTH) == HAS_BOTH) {
    printCalTable(calBar);
  }
}

static void updateCalibration(unsigned long now) {
  if (now - calStartMs >= LF_CAL_MS) {
    finishCalStep(now);
    return;
  }
  if (calN >= LF_CAL_MAX_SAMPLES) return;
  int raw[EYES_PER_LINE];
  lineReadBar(calBar == 0, raw);
  for (uint8_t i = 0; i < EYES_PER_LINE; i++) {
    calSum[i] += (uint32_t)raw[i];
    calSumSq[i] += (uint32_t)raw[i] * (uint32_t)raw[i];
    if (raw[i] < calMin[i]) calMin[i] = raw[i];
    if (raw[i] > calMax[i]) calMax[i] = raw[i];
  }
  calN++;
}

// ---------------- Phat hien line ----------------
// Trung binh co trong so do den cac mat HOP LE (mat bi loai khong tinh). Tra ve false neu khong co mat nao du den.
static bool weightedPos(const float d[], float &idxPos) {
  float sum = 0, wsum = 0;
  for (uint8_t i = 0; i < EYES_PER_LINE; i++) {
    if (eyeValid(i) && d[i] >= LF_NOISE) { sum += d[i]; wsum += d[i] * (i - 3.5f); }
  }
  if (sum <= 0) return false;
  idxPos = wsum / sum;
  return true;
}

// Doc 8 mat, loc EMA, hysteresis tung mat hop le. Tra ve true neu co it nhat 1 mat BAT.
static bool readLine(float &pos) {
  lineReadBar(activeBar == 0, lastRaw);
  float d[EYES_PER_LINE];
  bool any = false;
  for (uint8_t i = 0; i < EYES_PER_LINE; i++) {
    d[i] = 0;
    if (!eyeValid(i)) { eyeOn[i] = false; continue; }
    filt[i] += LF_EMA * (lastRaw[i] - filt[i]);
    d[i] = eyeD(i, filt[i]);
    if (eyeOn[i]) { if (d[i] <= LF_OFF) eyeOn[i] = false; }
    else if (d[i] >= LF_ON) eyeOn[i] = true;
    if (eyeOn[i]) any = true;
  }
  float idx = 0;
  if (!any || !weightedPos(d, idx)) return false;
  pos = outPos(idx);
  return true;
}

// Khoi tao bo loc tu so doc hien tai. So doc nay KHONG dung lam muc trang (muc trang chi lay tu hieu chuan).
static void primeFilter() {
  lineReadBar(activeBar == 0, lastRaw);
  for (uint8_t i = 0; i < EYES_PER_LINE; i++) {
    filt[i] = lastRaw[i];
    eyeOn[i] = eyeValid(i) && eyeD(i, filt[i]) >= LF_ON;
  }
}

// Vi tri tu bo loc hien tai (dung khi chua chay)
static bool currentPos(float &pos) {
  float d[EYES_PER_LINE];
  bool any = false;
  for (uint8_t i = 0; i < EYES_PER_LINE; i++) {
    d[i] = eyeValid(i) ? eyeD(i, filt[i]) : 0;
    if (eyeOn[i]) any = true;
  }
  float idx = 0;
  if (!any || !weightedPos(d, idx)) return false;
  pos = outPos(idx);
  return true;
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
  servoWriteUs(SERVO_PULSE_RUN);                      // Dung giua chung -> servo ve vi tri chay
  obstPausing = false;
  annoyActive = false;
  homeIgnore = false;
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

void lfStart(bool backupFirst, uint8_t startPoint) {
  if (backupFirst) activeBar = 0;                    // Nut chay: lui roi bam line bang thanh TRUOC
  const LfCal &cal = cals[activeBar];
  if ((cal.flags & HAS_BOTH) != HAS_BOTH) {
    Serial.print(F("[LF] Thanh "));
    Serial.print(barLabel(activeBar));
    Serial.print(F(" - TU CHOI: chua du mau (DEN="));
    Serial.print((cal.flags & HAS_BLACK) ? F("CO") : F("CHUA"));
    Serial.print(F(" TRANG="));
    Serial.print((cal.flags & HAS_WHITE) ? F("CO") : F("CHUA"));
    Serial.print(F("). Nut D"));
    Serial.print(activeBar == 0 ? BUTTON_LEARN : BUTTON_LEARN_REAR);
    Serial.println(F(" tren vach DEN, roi lan nua tren nen TRANG."));
    return;
  }
  if (validCount(activeBar) < LF_MIN_VALID_EYES) {
    Serial.print(F("[LF] TU CHOI: chi "));
    Serial.print(validCount(activeBar));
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
  if (!seen && !LF_TEST_MODE && !backupFirst) {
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
  obstPausing = false;
  servoWriteUs(SERVO_PULSE_RUN);
  obstArmed = true;
  skipRearm = false;
  obstClearSince = 0;
  obstStops = 0;
  curPos = lastPos = pos;
  iTerm = 0;                                          // Luot moi: xoa khau I
  pidReset(pos, now);
  curL = curR = 0;
  motorsOff();
  lfState = LF_RUNNING;
  backupPhase = backupFirst;
  annoyRefSet = false;
  homeIgnore = false;
  annoyActive = false;
  annoyAligning = false;
  annoyEnabled = false;
  servedAny = false;
  postN = 0;
  pingAt = 0;
  pingNext = 1;
  pingBeen2 = false;
  pingSkip = 0;
  for (uint8_t i = 0; i < PT_MAX; i++) pingKnown[i] = false;
  pointNo = 0;
  oppAttack = false;
  oppIgnore = false;
  fwdStartPhase = false;
  oppFwdStage = 0;
  if (LF_PORT_PINGPONG && startPoint >= 2 && startPoint <= 5) {   // NUT 2..5: cac diem truoc da dat -> chay qua
    pingNext = startPoint;
    pingSkip = startPoint - 1;
    Serial.print(F("[LF] NUT "));
    Serial.print(startPoint);
    Serial.print(F(": BO QUA DIEM 1.."));
    Serial.print(startPoint - 1);
    Serial.print(F(" -> dung o DIEM "));
    Serial.print(startPoint);
    Serial.println(F(", sau do chay nhu cu"));
  }
  if (startPoint == 6) {                              // NUT 6: TIEN thang bat line, TIEN sang san DOI THU
    backupPhase = false;
    fwdStartPhase = true;
    oppAttack = true;
    oppFwdStage = 1;
    pingNext = 2;                                     // Bo qua tru 1 doi thu, dung o tru 2
    pingSkip = 1;
    Serial.println(F("[LF] NUT 6: TIEN THANG bat line -> TIEN sang DOI THU, bo qua DIEM 1, DAP DIEM 2 -> R1 DAT -> LUI ve DAP DIEM 1, dung luon"));
  }
  blockPhase = 0;
  sonarSetStop(SONAR_STOP_MM, SONAR_CLEAR_MM);
  if (backupFirst && LF_ANNOY_MODE) {
    if (REAR_LINE_ENABLED && (cals[1].flags & HAS_BOTH) == HAS_BOTH && validCount(1) >= LF_MIN_VALID_EYES) {
      annoyActive = true;
      annoyEnabled = true;
      Serial.println(F("[LF] CHE DO QUAY NHIEU: LUI sang doi thu chan -> R1 gap -> TIEN dat tru -> LUI lai chan ... lap lai"));
    } else {
      Serial.println(F("[LF] Quay nhieu TAT: thanh SAU chua lay mau du (nut D52) -> chay nhiem vu nhu thuong"));
    }
  }
  sonarHolding = false;
  sonarReset();
  turnPhase = false;
  searchPhase = false;
  midCnt = 0;
  backupStartMs = now;
  driveFwd = (activeBar == 0);
  if (backupPhase) {
    driveFwd = false;
    wheelReset(now);
    bkStart[0] = encSnapL().count;
    bkStart[1] = encSnapR().count;
    syncReset(now, LF_BACKUP_PWM);
    Serial.print(F("[LF] LUI THANG dong bo | bo qua line "));
    Serial.print(LF_BK_IGNORE_COUNTS);
    Serial.print(F(" xung (PWM "));
    Serial.print(LF_BACKUP_PWM);
    Serial.print(F(") | tu "));
    Serial.print(LF_BK_SLOW_COUNTS);
    Serial.print(F(" xung lui cham (PWM "));
    Serial.print(LF_BACKUP_SLOW_PWM);
    Serial.print(F(") | chi nhan line NUA PHAI | toi da "));
    Serial.print(LF_BK_MAX_COUNTS);
    Serial.println(F(" xung -> xoay phai tai cho toi khi mat giua thay line -> PID"));
  }
  if (fwdStartPhase) {
    driveFwd = true;
    wheelReset(now);
    syncReset(now, LF_FWDSTART_PWM);
    Serial.print(F("[LF] TIEN THANG dong bo (PWM "));
    Serial.print(LF_FWDSTART_PWM);
    Serial.print(F(") | bo qua line "));
    Serial.print(LF_FWDSTART_IGNORE_COUNTS);
    Serial.print(F(" xung | toi da "));
    Serial.print(LF_FWDSTART_MAX_COUNTS);
    Serial.println(F(" xung -> mat giua thay line -> BAM LINE TIEN (khong xoay)"));
  }
  Serial.print(F("[LF] SAN SANG | thanh "));
  Serial.print(activeBar == 0 ? F("TRUOC -> TIEN") : F("SAU -> LUI"));
  Serial.print(F(" | mat hop le "));
  Serial.print(validCount(activeBar));
  if (LF_FOLLOW_PWM_MODE) {
    Serial.print(F("/8 | BAM LINE THEO PWM: nen "));
    Serial.print(followPwm);
    Serial.print(F("/255 (cua >= "));
    Serial.print(LF_FOLLOW_MIN_PWM);
    Serial.print(F(")"));
  } else {
    Serial.print(F("/8 | toc do nen "));
    Serial.print(LF_BASE_SPEED, 0);
    Serial.print(F(" xung/s (cua >= "));
    Serial.print(LF_MIN_SPEED, 0);
    Serial.print(F(", PWM <= "));
    Serial.print(LF_MAX_PWM);
    Serial.print(F(")"));
  }
  Serial.print(F(" KP="));
  Serial.print(PID_KP, 1);
  Serial.print(F(" KI="));
  Serial.print(PID_KI, 1);
  Serial.print(F(" KD="));
  Serial.print(PID_KD, 2);
  Serial.print(F(" (I max "));
  Serial.print(PID_IMAX, 0);
  Serial.print(F(") | toi da "));
  Serial.print((LF_TEST_MODE ? LF_TEST_MAX_RUN_MS : LF_MAX_RUN_MS) / 1000);
  Serial.println(LF_TEST_MODE ? F(" s | CHE DO THU: thay line -> quay, khong thay -> dung cho. D50 / S de dung.")
                              : F(" s. D50 / S de dung."));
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

// ---------------- PID ----------------
// Giu khau I (line vong tron can be lai lien tuc) - chi xoa I khi bat dau luot chay moi (lfStart)
static void pidReset(float err, unsigned long now) {
  prevErr = err;
  dFilt = 0;
  pidP = pidD = 0;
  pidI = iTerm;
  lastPidMs = now;
}

// Tra ve luong bu TOC DO (xung/s): muc tieu TRAI = nen + corr, PHAI = nen - corr.
// integrate = false khi khong thay line that (dang doan huong) -> dong bang khau I.
static float pidStep(float err, bool integrate, unsigned long now) {
  float dt = (now - lastPidMs) / 1000.0f;
  lastPidMs = now;
  if (dt < 0.001f) dt = 0.001f;
  if (dt > 0.05f)  dt = 0.05f;                       // Loop bi tre (in Serial...) -> khong de D/I nhay vot

  pidP = PID_KP * err;

  float dRaw = (err - prevErr) / dt;
  prevErr = err;
  dFilt += LF_D_ALPHA * (dRaw - dFilt);
  pidD = PID_KD * dFilt;

  if (fabsf(err) > LF_I_RESET_ERR) {
    iTerm = 0;                                       // Lech qua xa (cua gat / sap mat line) -> bo I cu
  } else if (integrate && PID_KI > 0) {
    float iNew = iTerm + PID_KI * err * dt;
    if (iNew > PID_IMAX)  iNew = PID_IMAX;
    if (iNew < -PID_IMAX) iNew = -PID_IMAX;
    // Chong tich luy khi dau ra da bao hoa cung chieu (1 banh da cham 0 hoac tran)
    float u = pidP + iNew + pidD;
    bool saturated = fabsf(u) > PID_LIM && ((u > 0) == (err > 0));
    if (!saturated) iTerm = iNew;
  }
  pidI = iTerm;
  return pidP + pidI + pidD;
}

// ---------------- Vong toc do tung banh ----------------
static void wheelReset(unsigned long now) {
  spdPrev[0] = encSnapL().count;
  spdPrev[1] = encSnapR().count;
  for (uint8_t w = 0; w < 2; w++) {
    spd[w] = 0;
    tgt[w] = 0;
    wheelI[w] = LF_SPD_START_PWM;
  }
  spdMs = wheelMs = now;
}

// Do toc do (moi LF_SPD_WINDOW_MS) va tinh PWM tung banh de dat muc tieu tgt[]
static void wheelMeasure(unsigned long now) {
  if (now - spdMs >= LF_SPD_WINDOW_MS) {
    float dt = (now - spdMs) / 1000.0f;
    long c[2] = {encSnapL().count, encSnapR().count};
    for (uint8_t w = 0; w < 2; w++) {
      float v = (c[w] - spdPrev[w]) / dt;
      if (!driveFwd) v = -v;                         // Chay LUI: encoder dem am -> doi sang do lon
      spdPrev[w] = c[w];
      spd[w] += LF_SPD_EMA * (v - spd[w]);
    }
    spdMs = now;
  }
}

static void wheelStep(unsigned long now) {
  wheelMeasure(now);
  float dt = (now - wheelMs) / 1000.0f;
  wheelMs = now;
  if (dt > 0.05f) dt = 0.05f;
  uint8_t out[2];
  for (uint8_t w = 0; w < 2; w++) {
    if (tgt[w] <= 0) { wheelI[w] = 0; out[w] = 0; continue; }
    float err = tgt[w] - spd[w];
    float iNew = wheelI[w] + LF_SPD_KI * err * dt;
    if (iNew < 0) iNew = 0;
    if (iNew > LF_MAX_PWM) iNew = LF_MAX_PWM;
    wheelI[w] = iNew;
    out[w] = clampPwm(wheelI[w] + LF_SPD_KP * err);
  }
  curL = out[0];
  curR = out[1];
}

// ---------------- Chay DONG BO 2 banh (lui thang / xoay tai cho) ----------------
// sL, sR: +1 tien, -1 lui. Banh chu (LF_BACKUP_LEAD) chay PWM co dinh, banh con lai PI bam theo
// ca TOC DO lan QUANG DUONG (do lon xung) cua banh chu -> 2 banh di bang nhau.
static long syncStart[2] = {0, 0}, syncPrev[2] = {0, 0};
static float syncV[2] = {0, 0};
static unsigned long syncVms = 0;

static void syncReset(unsigned long now, uint8_t leadPwm) {
  long c[2] = {encSnapL().count, encSnapR().count};
  for (uint8_t w = 0; w < 2; w++) { syncStart[w] = syncPrev[w] = c[w]; syncV[w] = 0; }
  syncVms = wheelMs = now;
  wheelI[1 - LF_BACKUP_LEAD] = leadPwm * LF_BACKUP_INIT;
}

// Tiep tuc sau khi dung (sieu am): giu moc quang duong, chi bo toc do cu
static void syncResume(unsigned long now) {
  syncPrev[0] = encSnapL().count;
  syncPrev[1] = encSnapR().count;
  syncV[0] = syncV[1] = 0;
  syncVms = wheelMs = now;
}

static long syncDist() {                               // Quang duong TB 2 banh (xung) tu syncReset
  return (labs(encSnapL().count - syncStart[0]) + labs(encSnapR().count - syncStart[1])) / 2;
}

static bool syncStep(unsigned long now, int8_t sL, int8_t sR, uint8_t leadPwm) {
  const int8_t sg[2] = {sL, sR};
  long c[2] = {encSnapL().count, encSnapR().count};
  float dtv = (now - syncVms) / 1000.0f;
  if (dtv >= 0.02f) {
    for (uint8_t w = 0; w < 2; w++) {
      float m = sg[w] * (float)(c[w] - syncPrev[w]) / dtv;
      syncV[w] += 0.5f * (m - syncV[w]);
      syncPrev[w] = c[w];
      spd[w] = syncV[w];                                // Cho in log / khoa banh
    }
    syncVms = now;
  }
  float dt = (now - wheelMs) / 1000.0f;
  wheelMs = now;
  if (dt > 0.05f) dt = 0.05f;
  const uint8_t lead = LF_BACKUP_LEAD, fol = 1 - LF_BACKUP_LEAD;
  float pos[2];
  for (uint8_t w = 0; w < 2; w++) pos[w] = sg[w] * (float)(c[w] - syncStart[w]);
  float posErr = pos[lead] - pos[fol];                // > 0: banh theo dang HUT quang duong
  float spdErr = syncV[lead] - syncV[fol];
  float iNew = wheelI[fol] + (LF_SPD_KI * spdErr + LF_BK_KPOS_I * posErr) * dt;
  if (iNew < 0) iNew = 0;
  if (iNew > PWM_MAX_TEST) iNew = PWM_MAX_TEST;
  wheelI[fol] = iNew;
  float u = iNew + LF_SPD_KP * spdErr + LF_BK_KPOS * posErr;
  if (u < 0) u = 0;
  if (u > PWM_MAX_TEST) u = PWM_MAX_TEST;
  uint8_t out[2];
  out[lead] = leadPwm;
  out[fol] = (uint8_t)(u + 0.5f);
  curL = out[0];
  curR = out[1];
  if (sideFault(true) || sideFault(false)) return false;
  motorDriveSigned(sL * (int16_t)out[0], sR * (int16_t)out[1]);
  return true;
}

// Mat i cua thanh TRUOC nam o nua PHAI than xe? (theo LF_EYES_REVERSED: false -> S5..S8 ben phai)
static bool eyeIsRight(uint8_t i) {
  return LF_EYES_REVERSED ? (i <= 3) : (i >= 4);
}

static void printEyeMap() {                             // Vd: "TRAI ..#. | .##. PHAI"
  Serial.print(F(" | mat TRAI "));
  for (uint8_t k = 0; k < EYES_PER_LINE; k++) {
    uint8_t i = LF_EYES_REVERSED ? (EYES_PER_LINE - 1 - k) : k;   // In tu TRAI sang PHAI than xe
    if (k == 4) Serial.print(F(" | "));
    Serial.print(eyeOn[i] ? '#' : '.');
  }
  Serial.print(F(" PHAI"));
}

static void lockStart(unsigned long now);
static void lockStep(unsigned long now);
static bool lockSettled(unsigned long now);
static void resumeDriving(unsigned long now);
static bool frontNewObstacle(uint8_t mask);

// ---------------- Doi thanh bam line giua chung (quay nhieu) ----------------
// Phanh, doi sang thanh 'bar'; thanh moi thay line -> PID ngay chu ky sau, khong thay -> tim line.
static void switchBar(uint8_t bar, unsigned long now) {
  activeBar = bar;
  searchPhase = false;
  motorBrake();
  curL = curR = 0;
  tgt[0] = tgt[1] = 0;
  driving = false;
  lostCnt = 0;
  primeFilter();
  float pos = 0;
  if (currentPos(pos)) {
    curPos = lastPos = pos;
    lastSeenMs = now;
    seenCnt = LF_CONFIRM;
  } else {
    seenCnt = 0;
    searchPhase = true;
    searchStartMs = searchStageMs = now;
    searchStage = 0;
    searchRight = true;
    syncReset(now, LF_SEARCH_STRAIGHT_PWM);
  }
  iTerm = 0;                                          // Khau I cua thanh cu khong dung cho thanh moi
  pidReset(curPos, now);
  wheelReset(now);
  rampStartMs = now;
  driveStartMs = winMs = now;
  winL = encSnapL().count;
  winR = encSnapR().count;
}

// Quang duong CO DAU (xung, + = tien) tu moc bat dau lui
static long annoyNet() {
  return ((encSnapL().count - annoyRefL) + (encSnapR().count - annoyRefR)) / 2;
}

static void recordPost(long pos) {
  for (uint8_t i = 0; i < postN; i++) {
    if (labs(postPos[i] - pos) < LF_POST_MERGE) { postPos[i] = (postPos[i] + pos) / 2; return; }
  }
  if (postN >= POST_MAX) return;
  uint8_t k = postN++;
  while (k > 0 && postPos[k - 1] > pos) { postPos[k] = postPos[k - 1]; k--; }
  postPos[k] = pos;
}

// Khoang cach TB (trung vi) giua 2 tru canh nhau; 0 = chua biet
static long postSpacing() {
  if (postN < 2) return 0;
  long d[POST_MAX];
  uint8_t n = 0;
  for (uint8_t i = 1; i < postN; i++) d[n++] = postPos[i] - postPos[i - 1];
  for (uint8_t i = 1; i < n; i++) {                   // Sap xep chen (n <= 15)
    long v = d[i];
    int8_t j = i - 1;
    while (j >= 0 && d[j] > v) { d[j + 1] = d[j]; j--; }
    d[j + 1] = v;
  }
  return d[n / 2];
}

static long homeTarget();

// Con bao nhieu xung toi tru CAN DUNG tiep theo (phia truoc); -1 = chua biet
static long nextPostDist(long net) {
  long lb = net - 300;
  long ht = homeTarget();
  if (lb < ht) lb = ht;
  for (uint8_t i = 0; i < postN; i++) if (postPos[i] >= lb) return postPos[i] - net;
  long sp = postSpacing();
  if (sp <= 0) return -1;
  long pred = (servedAny ? lastServedNet : 0) + sp;
  if (pred < lb) pred += ((lb - pred + sp - 1) / sp) * sp;   // Nhay thang, khong lap
  return pred - net;
}

// PWM nen khi TIEN tim tru: xa -> nhanh, gan -> cham cho dung chuan
// Vi tri (L + R) / 2 cua DIEM n: da toi thi lay that, chua toi -> DIEM 3 + (n - 3) x khoang cach TB diem 1..3
static bool predictPoint(uint8_t n, long &pos) {
  if (n >= PT_MAX) return false;
  if (pingKnown[n]) { pos = pingPos[n]; return true; }
  if (!pingKnown[1] || !pingKnown[3]) return false;
  long sp = (pingPos[3] - pingPos[1]) / 2;
  if (sp <= 0) return false;
  uint8_t k = 3;
  for (uint8_t i = 4; i < n; i++) if (pingKnown[i]) k = i;   // Diem da biet gan nhat truoc n
  pos = pingPos[k] + (long)(n - k) * sp;
  return true;
}

static float cruisePwm() {
  if (LF_PORT_PINGPONG && !annoyEnabled && pingNext <= 3 && pingKnown[pingNext] && obstArmed) {
    long d = labs((encSnapL().count + encSnapR().count) / 2 - pingPos[pingNext]);
    if (d < LF_APPROACH_COUNTS && followPwm > LF_APPROACH_PWM) return LF_APPROACH_PWM;   // Sap toi diem da biet
  }
  if (!annoyEnabled || !annoyRefSet) return followPwm;
  long d = nextPostDist(annoyNet());
  if (d < 0) return LF_APPROACH_PWM;                  // Chua biet tru o dau -> cham, de laser bat kip
  return d > LF_APPROACH_COUNTS ? LF_HOME_PWM : LF_APPROACH_PWM;
}

// Luc TIEN VE: bo qua tru cho toi vi tri nay (xung tu moc). Da dat tru nao -> phai qua tru do moi nhan tru moi.
static long homeTarget() {
  return servedAny ? lastServedNet + LF_OBST_MIN_TRAVEL : -LF_ANNOY_HOME_MARGIN;
}

static void annoyReturn(unsigned long now, const __FlashStringHelper *why) {
  ownSideLogged = false;
  annoyActive = false;
  blockPhase = 0;
  bool wasAligning = annoyAligning;
  annoyAligning = false;
  Serial.print(F("[LF] "));
  Serial.print(why);
  if (wasAligning) {                                  // Dang tien nan thang: cu the bam line TIEN lam nhiem vu
    Serial.println(F(" -> chua lui sang, TIEN lam nhiem vu luon"));
    obstArmed = true;
    obstClearSince = 0;
    return;
  }
  if (backupPhase || turnPhase) {                     // Chua lui sang: xoay xong se tu bam line TIEN
    Serial.println(F(" -> bo quay nhieu, xoay xong TIEN lam nhiem vu"));
    return;
  }
  if (sonarHolding) {
    runStartMs += now - sonarHoldMs;                  // Thoi gian dung chan khong tinh vao gioi han
    sonarHolding = false;
    sonarReset();
  }
  homeIgnore = annoyRefSet && annoyNet() < homeTarget();
  Serial.print(F(" -> TIEN ve (thanh TRUOC)"));
  if (homeIgnore) {
    Serial.print(servedAny ? F(", bo qua tru toi khi qua tru vua dat: con ") : F(", bo qua tru doi thu: con "));
    Serial.print(homeTarget() - annoyNet());
    Serial.print(F(" xung"));
  }
  Serial.println();
  obstArmed = true;
  obstClearSince = 0;
  switchBar(0, now);
}

// Dat xong 1 tru -> nhac servo, LUI lai sang doi thu chan tiep (cho R1 gap moi ve)
static void annoyFromPort(unsigned long now) {
  resumeDriving(now);                                 // Servo ve 840, khong tinh thoi gian dung, reset PID
  obstArmed = true;
  obstClearSince = 0;
  portBaseSet = false;
  if (!annoyRefSet) {                                 // Chua co moc (khong qua lui/xoay): lay tru nay lam moc
    annoyRefL = encSnapL().count;
    annoyRefR = encSnapR().count;
    annoyRefSet = true;
    postN = 0;
  }
  recordPost(annoyNet());
  lastServedNet = annoyNet();
  servedAny = true;
  annoyActive = true;
  blockPhase = 0;
  annoyAligning = false;
  homeIgnore = false;
  annoyPostNear = true;                               // Dang canh tru vua dat
  annoyPosts = 0;
  Serial.print(F("[LF] Nhac servo, ROI TRAM (vi tri "));
  Serial.print(lastServedNet);
  Serial.println(F(" xung) -> LUI sang doi thu chan, cho R1 gap moi ve tru TIEP THEO"));
  switchBar(1, now);
}

// ---------------- Vat can ----------------
// Tra ve true neu 2 banh phai DUNG trong chu ky nay (dang dung truoc vat can).
static bool obstacleStep(unsigned long now) {
  if (!OBST_ENABLED || !obstPresent()) return false;
  // Ghi vi tri moi tru laser thay (ban do tru), ke ca luc bo qua
  if (annoyEnabled && annoyRefSet && !obstPausing) {
    bool near = obstNear();
    if (near && !annoyPostNear) {
      recordPost(annoyNet());
      if (annoyActive || homeIgnore) {
        annoyPosts++;
        Serial.print(F("[LF] Bo qua tru o "));
        Serial.print(annoyNet());
        Serial.print(F(" xung (ban do "));
        Serial.print(postN);
        Serial.print(F(" tru, cach "));
        Serial.print(postSpacing());
        Serial.println(F(")"));
      }
    }
    annoyPostNear = near;
  }
  if (annoyActive) return false;                      // Lui sang doi thu / tien nan thang: khong dung o tru
  if (homeIgnore) {
    if (annoyNet() < homeTarget()) return false;
    homeIgnore = false;
    obstArmed = !obstNear();                          // Dang canh tru ngay moc -> doi qua no roi moi nhan
    obstClearSince = 0;
    obstResumeL = encSnapL().count;
    obstResumeR = encSnapR().count;
    Serial.println(servedAny ? F("[LF] DA QUA TRU VUA DAT -> dung o tru TIEP THEO")
                             : F("[LF] VE TOI MOC -> bat dau dung o tru cua minh"));
    return false;
  }
  if (oppAttack && oppIgnore) {                       // Lui qua san minh: bo qua tru toi khi qua DIEM 1
    if ((encSnapL().count + encSnapR().count) / 2 > oppIgnorePos) return false;
    oppIgnore = false;
    obstArmed = !obstNear();                          // Dang canh tru -> doi qua roi moi nhan
    obstClearSince = 0;
    obstResumeL = encSnapL().count;
    obstResumeR = encSnapR().count;
    Serial.println(F("[LF] DA QUA DIEM 1 -> vao san DOI THU, dung o tru dau tien de DAP"));
    return false;
  }
  if (activeBar == 1 && !LF_OBST_WHEN_REVERSE) return false;
  if (obstPausing) {                                  // DUNG HAN + KHOA BANH -> cho nut D40/D42/D44
    lockStep(now);
    if (!servoUp && (lockSettled(now) || now - obstPauseMs >= LF_SERVO_WAIT_MS)) {
      servoUp = true;
      servoUpMs = now;
      servoWriteUs(SERVO_PULSE_OBST);
      portSnapValid = r1Valid();
      portSnap = r1PlacedLevel();
      portPlacedMs = 0;
      portBaseSet = false;
      portBlockedMs = 0;
      portGrabPrev = r1Valid() && r1Holding();
      Serial.print(F("[LF] Xe da dung yen ("));
      Serial.print(now - obstPauseMs);
      Serial.print(F(" ms) -> servo LEN 2170 us (tram READY, "));
      if (oppAttack) {
        if (oppFwdStage == 1) Serial.print(F("DIEM 2 DOI THU - R1 DAT -> LUI ve DIEM 1 DOI THU"));
        else Serial.print(F("TRU DOI THU - dung luon"));
      }
      else if (LF_PORT_PINGPONG && !annoyEnabled) {
        Serial.print(F("DIEM "));
        Serial.print(pingAt);
        if (pingAt == 3) Serial.print(F(" - DUNG HAN O DAY"));
        else if (pingAt == 1 && pingBeen2) Serial.print(F(" - R1 DANG CAM -> DIEM 3, R1 DAT -> DIEM 2"));
      }
      else {
        Serial.print(F("DIEM "));
        Serial.print(pointNo);
        if (LF_LAST_OWN_POINT && pointNo >= LF_LAST_OWN_POINT) Serial.print(F(" (cuoi) - R1 THA -> 2 s -> sang tru DOI THU"));
      }
      Serial.print(F(") | R1: "));
      if (LF_PORT_LAST && (int)obstStops >= (int)LF_PORT_LAST) Serial.println(F("TRU CUOI -> DUNG HAN O DAY"));
      else if (!LF_PORT_LEAVE_ON_GRAB) Serial.println(portSnapValid ? F("co tin, cho R1 dat WIP") : F("MAT SONG, cho tin"));
      else if (!r1Valid()) Serial.println(F("MAT SONG, cho tin roi cho R1 GAP"));
      else Serial.println(portGrabPrev ? F("DANG CAM SAN -> cho R1 nha roi GAP lai moi di")
                                       : F("cho R1 GAP de sang tru tiep"));
    }
    if (servoUp) {
      // Moc sieu am phia truoc (sau khi xe dung yen va sieu am do vai lan)
      if (!portBaseSet && now - servoUpMs >= LF_PORT_BASE_DELAY_MS) {
        portBaseSet = true;
        Serial.print(F("[LF] Moc sieu am tai tram:"));
        for (uint8_t i = 0; i < SONAR_COUNT; i++) {
          portBase[i] = sonarMm(i);
          if (!(SONAR_FRONT_MASK & (1 << i))) continue;
          Serial.print(F(" ["));
          Serial.print(sonarName(i));
          Serial.print(F("] "));
          if (portBase[i] < 0) Serial.print('-'); else { Serial.print(portBase[i] / 10.0f, 1); Serial.print(F(" cm")); }
        }
        Serial.println(F(" (chi vat GAN HON moc 5 cm moi tinh la vat can)"));
      }
      if (portBaseSet && frontNewObstacle(SONAR_FRONT_MASK)) {
        if (portBlockedMs == 0) Serial.println(F("[LF] Phia truoc co VAT CAN MOI -> chua roi tram"));
        portBlockedMs = now | 1;
      }
      // Muc GPIO6 goc: lay luc tram READY; neu luc do mat song thi lay lan dau co tin lai
      if (!portSnapValid && r1Valid()) { portSnapValid = true; portSnap = r1PlacedLevel(); }
      // R1 THA WIP (GPIO6 doi muc khi co tin) -> giu them LF_PORT_PLACED_SETTLE_MS roi sang tram moi
      if (portPlacedMs == 0 && portSnapValid && r1Valid() && r1PlacedLevel() != portSnap) {
        portPlacedMs = now | 1;
        Serial.print(F("[LF] R1 THA WIP sau "));
        Serial.print((now - servoUpMs) / 1000.0f, 1);
        Serial.print(F(" s -> giu them "));
        Serial.print(LF_PORT_PLACED_SETTLE_MS);
        Serial.println(F(" ms (tha thanh cong) roi sang tram tiep"));
      }
      if (oppAttack) {
        if (oppFwdStage != 1) return true;            // O tru doi thu (cuoi): dung luon, servo da dap
        // NUT 6: DIEM 2 DOI THU -> R1 DAT + giu -> LUI ve DIEM 1 DOI THU
        if (!(portPlacedMs && now - portPlacedMs >= LF_PORT_PLACED_SETTLE_MS)) return true;
        if (!(REAR_LINE_ENABLED && (cals[1].flags & HAS_BOTH) == HAS_BOTH)) {
          if (portPlacedMs != 1) Serial.println(F("[LF] !!! Thanh SAU chua lay mau (nut D52) -> KHONG lui ve DIEM 1 DOI THU, dung o day"));
          portPlacedMs = 1;
          return true;
        }
        Serial.println(F("[LF] DIEM 2 DOI THU xong -> nhac servo, LUI (thanh SAU) ve DIEM 1 DOI THU, dap roi dung luon"));
        resumeDriving(now);
        portBaseSet = false;
        oppFwdStage = 2;
        switchBar(1, now);
        return false;
      }
      // 29/11: tru cuoi -> dung han; con lai roi tru khi R1 GAP (canh len cua D42)
      if (LF_PORT_LAST && (int)obstStops >= (int)LF_PORT_LAST) return true;
      // 29/11: CON THOI - diem 3 dung han; ve lai diem 1 ma R1 dang cam -> tien qua diem 2 toi diem 3
      if (LF_PORT_PINGPONG && !annoyEnabled) {
        if (pingAt == 3) {                            // DIEM 3: R1 DAT -> giu 2 s -> LUI sang phong toa doi thu
          if (!(portPlacedMs && now - portPlacedMs >= LF_PORT_PLACED_SETTLE_MS)) return true;
          if (!(REAR_LINE_ENABLED && (cals[1].flags & HAS_BOTH) == HAS_BOTH)) {
            if (portPlacedMs != 1) Serial.println(F("[LF] !!! Thanh SAU chua lay mau (nut D52) -> KHONG lui sang doi thu, dung o DIEM 3"));
            portPlacedMs = 1;
            return true;
          }
          Serial.println(F("[LF] DIEM 3 xong -> LUI sang PHONG TOA doi thu (nho DIEM 3 de quay ve DIEM 4)"));
          annoyEnabled = true;                        // Tu day: che do quay nhieu (lui chan / tien ve tru tiep)
          annoyRefSet = false;                        // Moc = DIEM 3 (annoyFromPort dat)
          postN = 0;
          annoyFromPort(now);
          return false;
        }
        bool clear = portBlockedMs == 0 || now - portBlockedMs >= LF_PORT_CLEAR_MS;
        if (pingAt == 1 && pingBeen2 && r1Valid() && r1Holding() && clear) {
          if (portBlockedMs) Serial.println(F("[LF] Phia truoc da thoang"));
          Serial.println(F("[LF] R1 DANG CAM o DIEM 1 -> nhac servo, TIEN qua DIEM 2 (bo qua) toi DIEM 3"));
          resumeDriving(now);
          portBaseSet = false;
          pingNext = 3;
          pingSkip = 1;
          if (activeBar != 0) switchBar(0, now);
          return false;
        }
      }
      if (LF_PORT_LEAVE_ON_GRAB && !annoyEnabled) {
        bool grab = r1Valid() && r1Holding();
        bool edge = grab && !portGrabPrev;
        portGrabPrev = grab;
        bool clear = portBlockedMs == 0 || now - portBlockedMs >= LF_PORT_CLEAR_MS;
        if (edge && !clear) { portGrabPrev = false; return true; }   // Vat can phia truoc: giu canh, di khi thoang
        if (edge) {
          if (portBlockedMs) Serial.println(F("[LF] Phia truoc da thoang"));
          Serial.print(F("[LF] R1 GAP WIP sau "));
          Serial.print((now - servoUpMs) / 1000.0f, 1);
          Serial.println(F(" s -> nhac servo, ROI TRU -> sang tru tiep theo"));
          resumeDriving(now);
          return false;
        }
        return true;
      }
      // Quay nhieu: roi tram bang cach LUI -> phia truoc co vat cung khong sao (sieu am SAU lo khi lui)
      bool pingBack = LF_PORT_PINGPONG && !annoyEnabled && pingAt == 2;   // Roi diem 2 bang cach LUI
      bool frontClear = annoyEnabled || pingBack || portBlockedMs == 0 || now - portBlockedMs >= LF_PORT_CLEAR_MS;
      if (portPlacedMs && now - portPlacedMs >= LF_PORT_PLACED_SETTLE_MS && annoyEnabled &&
          LF_LAST_OWN_POINT && pointNo >= LF_LAST_OWN_POINT) {
        bool clr = portBlockedMs == 0 || now - portBlockedMs >= LF_PORT_CLEAR_MS;
        if (!clr) return true;                        // Phia truoc co vat -> cho thoang
        Serial.print(F("[LF] DIEM "));
        Serial.print(pointNo);
        if (!(REAR_LINE_ENABLED && (cals[1].flags & HAS_BOTH) == HAS_BOTH)) {
          if (portPlacedMs != 1) Serial.println(F(" xong nhung thanh SAU chua lay mau (nut D52) -> KHONG lui, dung o day"));
          portPlacedMs = 1;
          return true;
        }
        Serial.println(F(" xong (R1 tha + 2 s) -> nhac servo, LUI sang san DOI THU, bo qua tru minh toi khi qua DIEM 1"));
        resumeDriving(now);
        portBaseSet = false;
        oppAttack = true;
        oppIgnore = pingKnown[1];
        oppIgnorePos = pingPos[1] - LF_OWN_SIDE_MARGIN;
        annoyActive = false;
        homeIgnore = false;
        switchBar(1, now);
        return false;
      }
      if (portPlacedMs && now - portPlacedMs >= LF_PORT_PLACED_SETTLE_MS && frontClear && annoyEnabled) {
        annoyFromPort(now);
        return false;
      }
      if (portPlacedMs && now - portPlacedMs >= LF_PORT_PLACED_SETTLE_MS && frontClear) {
        if (portBlockedMs) Serial.println(F("[LF] Phia truoc da thoang"));
        if (LF_PORT_PINGPONG && !annoyEnabled) {
          bool rearOk = REAR_LINE_ENABLED && (cals[1].flags & HAS_BOTH) == HAS_BOTH;
          if (pingBack && !rearOk) {
            if (portPlacedMs != 1) Serial.println(F("[LF] !!! Thanh SAU chua lay mau (nut D52) -> KHONG lui ve diem 1, dung o day"));
            portPlacedMs = 1;                         // Chi bao 1 lan, dung luon
            return true;
          }
          resumeDriving(now);
          portBaseSet = false;
          pingNext = pingBack ? 1 : 2;
          if (pingBack) {
            Serial.println(F("[LF] Nhac servo, ROI DIEM 2 -> LUI (thanh SAU) ve DIEM 1 (toi do R1 DANG CAM -> sang DIEM 3)"));
            switchBar(1, now);
          } else {
            Serial.println(F("[LF] Nhac servo, ROI DIEM 1 -> TIEN (thanh TRUOC) sang DIEM 2"));
            if (activeBar != 0) switchBar(0, now);
          }
          return false;
        }
        Serial.println(F("[LF] Nhac servo, ROI TRAM -> sang tram tiep theo"));
        resumeDriving(now);
        return false;
      }
      // KHONG co du phong theo thoi gian: R1 phai dat xong moi roi tram (nut D40/D42/D44 khi tap)
    }
    return true;
  }
  int mm = obstDistanceMm();
  if (!obstArmed) {
    long trav = (labs(encSnapL().count - obstResumeL) + labs(encSnapR().count - obstResumeR)) / 2;
    if (mm < 0 || mm > LF_OBST_CLEAR_MM) { if (obstClearSince == 0) obstClearSince = now | 1; }
    else obstClearSince = 0;
    unsigned long clrMs = skipRearm ? LF_SKIP_CLEAR_MS : LF_OBST_CLEAR_MS;
    if (trav >= LF_OBST_MIN_TRAVEL && obstClearSince && now - obstClearSince >= clrMs) {
      obstArmed = true;
      skipRearm = false;
      Serial.print(F("[LF] DA QUA VAT CAN (enc "));
      Serial.print((encSnapL().count + encSnapR().count) / 2);
      Serial.print(F(", di "));
      Serial.print(trav);
      Serial.println(F(" xung) -> theo doi vat can tiep theo"));
    }
    return false;
  }
  if (obstNear()) {
    if (LF_PORT_PINGPONG && !annoyEnabled && pingSkip > 0) {   // Di diem 3: chay qua diem 2, khong dung
      uint8_t skipped = pingNext - pingSkip;          // Diem dang chay qua (khong dung)
      pingSkip--;
      if (driveFwd && skipped >= 1 && skipped < PT_MAX && !pingKnown[skipped]) {
        pingPos[skipped] = (encSnapL().count + encSnapR().count) / 2;   // Van nho vi tri de ve / du doan
        pingKnown[skipped] = true;
      }
      obstArmed = false;                              // Doi qua han tru nay roi moi nhan tru tiep
      skipRearm = true;                               // Chay nhanh qua tru -> thoang ngan la nhan tru tiep
      obstClearSince = 0;
      obstResumeL = encSnapL().count;
      obstResumeR = encSnapR().count;
      Serial.print(F("[LF] Bo qua DIEM "));
      Serial.print(skipped);
      Serial.print(F(" ("));
      Serial.print(mm);
      Serial.print(F(" mm, enc "));
      Serial.print((encSnapL().count + encSnapR().count) / 2);
      Serial.print(F(") -> chay tiep toi DIEM "));
      Serial.println(pingNext);
      return false;
    }
    if (annoyEnabled && annoyRefSet) recordPost(annoyNet());
    if (oppAttack) {
      Serial.println(F("[LF] TOI TRU DOI THU -> dung, servo DAP"));
    } else if (LF_PORT_PINGPONG && !annoyEnabled) {
      pingAt = pingNext;
      if (pingAt == 2) pingBeen2 = true;
      pointNo = pingAt;
      if (pingAt >= 4) {                              // Nut 4 / 5: tu day chay quay nhieu nhu sau diem 3
        annoyEnabled = true;
        annoyRefSet = false;
        postN = 0;
      }
    } else {
      pointNo++;
    }
    obstPausing = true;
    obstPauseMs = now;
    servoUp = false;                                  // Servo LEN sau khi xe dung yen (lockSettled)
    obstStops++;
    curL = curR = 0;
    tgt[0] = tgt[1] = 0;
    lockStart(now);                                   // Phanh nguoc (dung gap) roi giu vi tri
    lockExtra = driveFwd ? portOffset : -portOffsetRev;  // Do lech cho dung o tru (theo chieu dang chay)
    if (!oppAttack && driveFwd && pointNo >= 1 && pointNo < PT_MAX && !pingKnown[pointNo]) {
      pingPos[pointNo] = (lockHitPos[0] + lockHitPos[1]) / 2;  // Nho lan dau toi (TIEN) -> cham lai lan sau
      pingKnown[pointNo] = true;
    }
    lockStep(now);
    Serial.print(F("[LF] VAT CAN "));
    Serial.print(mm);
    Serial.print(F(" mm < "));
    Serial.print(LF_OBST_STOP_MM);
    Serial.print(F(" (enc "));
    Serial.print((lockHitPos[0] + lockHitPos[1]) / 2);
    Serial.print(F(") -> DUNG HAN, phanh + keo ve, servo len khi dung yen (lan "));
    Serial.print(obstStops);
    Serial.println(F("). Cho R1 tha WIP."));
    return true;
  }
  return false;
}

// ---------------- Khoa banh ----------------
static void lockStart(unsigned long now) {
  long c[2] = {encSnapL().count, encSnapR().count};
  // Toc do ban dau (co dau) tu vong toc do dang chay: lui -> am; cua phai: banh phai dung
  float sgn = driveFwd ? 1.0f : -1.0f;
  lockV[0] = sgn * spd[0];
  lockV[1] = sgn * spd[1];
  for (uint8_t w = 0; w < 2; w++) {
    lockPrev[w] = c[w];
    // Diem phat hien vat ~ LF_DETECT_LATENCY_S truoc luc xac nhan
    lockHitPos[w] = c[w] - (long)(lockV[w] * LF_DETECT_LATENCY_S);
  }
  lockT0 = lockVMs = now;
  lockBraking = true;
  lockSettleMs = 0;
  holdStuckMs[0] = holdStuckMs[1] = 0;
  holdBoost[0] = holdBoost[1] = 0;
}

static int16_t clampSigned(float u, int16_t lo, int16_t hi) {
  float a = u < 0 ? -u : u;
  if (a < lo) a = lo;
  if (a > hi) a = hi;
  return (int16_t)(u < 0 ? -a : a);
}

static void lockStep(unsigned long now) {
  long c[2] = {encSnapL().count, encSnapR().count};
  float dt = (now - lockVMs) / 1000.0f;
  if (dt >= 0.01f) {
    for (uint8_t w = 0; w < 2; w++) {
      float v = (c[w] - lockPrev[w]) / dt;
      lockV[w] += 0.5f * (v - lockV[w]);
      lockPrev[w] = c[w];
    }
    lockVMs = now;
  }
  int16_t out[2] = {0, 0};
  if (lockBraking) {
    bool done = fabsf(lockV[0]) < LF_BRAKE_DONE_SPEED && fabsf(lockV[1]) < LF_BRAKE_DONE_SPEED &&
                now - lockT0 >= 30;
    if (done || now - lockT0 >= LF_BRAKE_MAX_MS) {
      lockBraking = false;
      lockPos[0] = (LF_LOCK_RETURN ? lockHitPos[0] : c[0]) + lockExtra;   // Keo ve cho phat hien vat (+ do lech tru)
      lockPos[1] = (LF_LOCK_RETURN ? lockHitPos[1] : c[1]) + lockExtra;
      Serial.print(F("[LF] PHANH XONG sau "));
      Serial.print(now - lockT0);
      Serial.print(F(" ms | troi them TRAI="));
      Serial.print(labs(c[0] - lockHitPos[0]));
      Serial.print(F(" PHAI="));
      Serial.print(labs(c[1] - lockHitPos[1]));
      Serial.println(LF_LOCK_RETURN ? F(" xung -> KEO VE cho phat hien vat roi GIU") : F(" xung -> GIU VI TRI"));
    } else {
      for (uint8_t w = 0; w < 2; w++) {
        if (lockV[w] > LF_BRAKE_DONE_SPEED)       out[w] = -(int16_t)LF_BRAKE_PWM;   // Dang tien -> day lui
        else if (lockV[w] < -LF_BRAKE_DONE_SPEED) out[w] = LF_BRAKE_PWM;             // Dang lui -> day tien
      }
      motorDriveSigned(out[0], out[1]);
      return;
    }
  }
  // Giu vi tri: lech > vung chet -> keo ve; trong vung chet -> phanh noi tat (0)
  bool inBand = true;
  for (uint8_t w = 0; w < 2; w++) {
    long err = lockPos[w] - c[w];
    if (labs(err) > LF_HOLD_DEADBAND) {
      // Keo ve ma banh khong nhuc nhich (ma sat) -> tang dan luc; het luc van ket -> nhan cho hien tai, phanh
      const uint8_t boostMax = LF_HOLD_MAX_PWM - LF_HOLD_MIN_PWM;
      if (fabsf(lockV[w]) < LF_HOLD_STUCK_SPEED) {
        if (holdBoost[w] < boostMax) {
          holdBoost[w] = (holdBoost[w] + LF_HOLD_BOOST_STEP > boostMax) ? boostMax : holdBoost[w] + LF_HOLD_BOOST_STEP;
          holdStuckMs[w] = 0;
        } else if (holdStuckMs[w] == 0) {
          holdStuckMs[w] = now | 1;
        } else if (now - holdStuckMs[w] >= LF_HOLD_STUCK_MS) {
          lockPos[w] = c[w];
          holdStuckMs[w] = 0;
          holdBoost[w] = 0;
          continue;                                   // out = 0 -> phanh
        }
      } else {
        holdStuckMs[w] = 0;
      }
      out[w] = clampSigned(LF_HOLD_KP * err, LF_HOLD_MIN_PWM + holdBoost[w], LF_HOLD_MAX_PWM);
      inBand = false;
    } else {
      holdStuckMs[w] = 0;
      holdBoost[w] = 0;
    }
  }
  if (!inBand) lockSettleMs = 0;
  else if (lockSettleMs == 0) lockSettleMs = now | 1;
  motorDriveSigned(out[0], out[1]);
}

// Xe da dung yen tai cho khoa (het phanh, 2 banh trong vung chet du LF_SERVO_SETTLE_MS)?
static bool lockSettled(unsigned long now) {
  return !lockBraking && lockSettleMs != 0 && now - lockSettleMs >= LF_SERVO_SETTLE_MS;
}

// Sieu am i co vat MOI (gan hon moc Load Port >= margin, < SONAR_STOP_MM)? Khong co moc -> moi vat < nguong.
static bool sonarNewObstacle(uint8_t i) {
  int mm = sonarMm(i);
  if (mm < SONAR_MIN_MM || mm >= SONAR_STOP_MM) return false;
  if (!portBaseSet || portBase[i] < 0) return true;
  return mm < portBase[i] - LF_PORT_SONAR_MARGIN_MM;
}

static bool frontNewObstacle(uint8_t mask) {
  for (uint8_t i = 0; i < SONAR_COUNT; i++) if ((mask & (1 << i)) && sonarNewObstacle(i)) return true;
  return false;
}

// Cam bien sieu am can kiem tra theo huong dang chay (0 = dang dung, khong kiem tra)
static uint8_t sonarMaskNow() {
  if (lfState != LF_RUNNING) return 0;
  if (sonarHolding) return sonarHoldMask;             // Dang dung: van do de biet khi nao het vat
  if (backupPhase) return SONAR_REAR_MASK;            // Lui dau luot
  if (fwdStartPhase) return SONAR_FRONT_MASK;         // NUT 6: tien thang ra o
  if (searchPhase) return activeBar == 0 ? SONAR_FRONT_MASK : SONAR_REAR_MASK;
  if (turnPhase) return SONAR_FRONT_MASK;             // Cua phai (banh trai tien)
  // Dang chay HOAC dang giu Load Port: do phia truoc -> het thoi gian giu ma phia truoc co vat thi chua di,
  // vat di khoi (> SONAR_CLEAR_MM) moi sang tram tiep theo
  if (driving) return activeBar == 0 ? SONAR_FRONT_MASK : SONAR_REAR_MASK;
  return 0;
}

uint8_t lfSonarMask() { return sonarMaskNow(); }

static void updateRun(unsigned long now) {
  if (!obstPausing && !sonarHolding && now - runStartMs >= (LF_TEST_MODE ? LF_TEST_MAX_RUN_MS : LF_MAX_RUN_MS)) {
    finishRun(F("het thoi gian toi da"));
    return;
  }
  if (now - lastCtrlMs < LF_PERIOD_MS) return;
  lastCtrlMs = now;

  // Quay nhieu: R1 GAP WIP -> thoi chan, tien ve lam nhiem vu
  if (annoyActive && r1Valid() && r1Holding()) annoyReturn(now, F("R1 GAP WIP"));

  // Nguong sieu am: lui phong toa -> 50 cm (roi 15 cm khi nhich); con lai SONAR_STOP_MM
  bool blocking = annoyActive && activeBar == 1 && !LF_ANNOY_CHASE;
  if (blocking && blockPhase >= 2) sonarSetStop(LF_BLOCK_NEAR_MM, LF_BLOCK_NEAR_MM + 30);
  else if (blocking)               sonarSetStop(LF_BLOCK_STOP_MM, LF_BLOCK_STOP_MM + 30);
  else                             sonarSetStop(SONAR_STOP_MM, SONAR_CLEAR_MM);

  // Sieu am: vat < SONAR_STOP_MM theo huong dang chay -> DUNG + KHOA BANH, het vat tu di tiep
  if (!sonarHolding && !obstPausing) {               // Dang giu Load Port: sieu am chi chan viec roi tram
    uint8_t mask = sonarMaskNow();
    int8_t hit = sonarNear(mask);
    // Vua roi Load Port (dang bo qua hop do): vat khong gan hon moc (vd chinh hop Load Port) -> bo qua
    if (hit >= 0 && !obstArmed && portBaseSet && !sonarNewObstacle(hit)) hit = -1;
    if (hit >= 0) {
      sonarHolding = true;
      sonarHoldMs = now;
      sonarHoldMask = mask;
      sonarReset();                                   // Bat dau dem "het vat" tu dau
      lockStart(now);                                 // KHOA BANH: phanh nguoc roi giu vi tri
      lockExtra = 0;
      lockStep(now);
      curL = curR = 0;
      tgt[0] = tgt[1] = 0;
      if (blocking) blockPhase = (blockPhase >= 2) ? 3 : 1;
      Serial.print(!blocking ? F("[LF] SIEU AM ")
                   : blockPhase == 3 ? F("[LF] DA SAT DOI THU - KHOA BANH PHONG TOA, cho R1 DANG CAM | SIEU AM ")
                                     : F("[LF] THAY DOI THU - DUNG + KHOA, roi NHICH LAI GAN | SIEU AM "));
      Serial.print(sonarName(hit));
      Serial.print(F(": "));
      Serial.print(sonarMm(hit) / 10.0f, 1);
      Serial.print(F(" cm < "));
      Serial.print(SONAR_STOP_MM / 10);
      Serial.print(F(" cm -> DUNG + KHOA BANH, het vat (> "));
      Serial.print(SONAR_CLEAR_MM / 10);
      Serial.println(F(" cm) tu di tiep."));
    }
  }
  bool annoyBlock = annoyActive && activeBar == 1 && !LF_ANNOY_CHASE;   // Dung yen chan doi thu toi khi R1 gap
  if (sonarHolding && !annoyBlock && sonarClear(sonarHoldMask)) {
    Serial.print(F("[LF] HET VAT CAN (sieu am) sau "));
    Serial.print((now - sonarHoldMs) / 1000.0f, 1);
    Serial.println(F(" s -> TU DI TIEP"));
    resumeFromSonar(now);
  }
  // Phong toa: da dung o 50 cm -> cho xe dung yen roi LUI TU TU lai gan (< 15 cm)
  if (sonarHolding && annoyBlock && blockPhase == 1 && !lockBraking && now - sonarHoldMs >= LF_BLOCK_PAUSE_MS) {
    int dmin = -1;
    for (uint8_t i = 0; i < SONAR_COUNT; i++) {
      if (!(SONAR_REAR_MASK & (1 << i))) continue;
      int d = sonarMm(i);
      if (d >= SONAR_MIN_MM && (dmin < 0 || d < dmin)) dmin = d;
    }
    if (dmin >= 0 && dmin < LF_BLOCK_NEAR_MM) {
      blockPhase = 3;
      Serial.print(F("[LF] Da sat doi thu ("));
      Serial.print(dmin / 10.0f, 1);
      Serial.println(F(" cm) -> KHOA BANH PHONG TOA, cho R1 DANG CAM"));
    } else {
      blockPhase = 2;
      Serial.print(F("[LF] NHICH LAI GAN doi thu (dang "));
      if (dmin < 0) Serial.print('-'); else Serial.print(dmin / 10.0f, 1);
      Serial.print(F(" cm) toi < "));
      Serial.print(LF_BLOCK_NEAR_MM / 10);
      Serial.println(F(" cm"));
      sonarSetStop(LF_BLOCK_NEAR_MM, LF_BLOCK_NEAR_MM + 30);
      resumeFromSonar(now);
    }
  }
  if (sonarHolding) {
    lockStep(now);                                    // Phanh nguoc / giu vi tri bang encoder
    if (LF_LOG_PERIODIC && now - lastPrintMs >= 1000) {
      lastPrintMs = now;
      Serial.print(F("[LF] t="));
      Serial.print(now - runStartMs);
      Serial.print(lockBraking ? F(" PHANH (sieu am) ") : F(" KHOA BANH (sieu am) "));
      Serial.print((now - sonarHoldMs) / 1000);
      Serial.print(F(" s - cho het vat:"));
      for (uint8_t i = 0; i < SONAR_COUNT; i++) {
        if (!(sonarHoldMask & (1 << i))) continue;
        Serial.print(F(" ["));
        Serial.print(sonarName(i));
        Serial.print(F("] "));
        int mm = sonarMm(i);
        if (mm < 0) Serial.print('-'); else { Serial.print(mm / 10.0f, 1); Serial.print(F(" cm")); }
      }
      Serial.println();
    }
    return;
  }

  if (fwdStartPhase) {
    float fpos = 0;
    bool fseen = readLine(fpos);                      // Thanh TRUOC
    long dist = syncDist();
    bool mid = false;
    for (uint8_t i = LF_MID_FIRST; i <= LF_MID_LAST; i++) if (eyeOn[i]) mid = true;
    if (dist < LF_FWDSTART_IGNORE_COUNTS) mid = false; // Con trong o xuat phat
    if (mid) { if (seenCnt < 255) seenCnt++; } else seenCnt = 0;
    if (seenCnt >= LF_CONFIRM) {
      fwdStartPhase = false;
      motorBrake();
      curL = curR = 0;
      tgt[0] = tgt[1] = 0;
      if (fseen) { curPos = lastPos = fpos; lastSeenMs = now; }
      seenCnt = LF_CONFIRM;                           // Chu ky sau bam line PID ngay
      lostCnt = 0;
      driving = false;
      driveFwd = true;
      Serial.print(F("[LF] TIEN THANG THAY LINE sau "));
      Serial.print(dist);
      Serial.print(F(" xung ("));
      Serial.print(now - backupStartMs);
      Serial.print(F(" ms) | vi tri="));
      Serial.print(curPos, 2);
      printEyeMap();
      Serial.println(F(" -> BAM LINE TIEN sang DOI THU"));
      return;
    }
    if (dist >= LF_FWDSTART_MAX_COUNTS || now - backupStartMs >= LF_BACKUP_MAX_MS) {
      Serial.print(F("[LF] TIEN "));
      Serial.print(dist);
      Serial.print(F(" xung KHONG THAY LINE"));
      printEyeMap();
      Serial.println();
      finishRun(F("tien thang qua xa chua thay line"));
      return;
    }
    driveFwd = true;
    if (!syncStep(now, +1, +1, LF_FWDSTART_PWM)) { finishRun(F("driver: chan bi khoa bao ve")); return; }
    if (!motorDriveCheck())                       { finishRun(F("driver: chan IN doc lai sai (chap / qua tai)")); return; }
    if (LF_LOG_PERIODIC && now - lastPrintMs >= LF_PRINT_MS) {
      lastPrintMs = now;
      Serial.print(F("[LF] t="));
      Serial.print(now - runStartMs);
      Serial.print(dist < LF_FWDSTART_IGNORE_COUNTS ? F(" TIEN (bo qua) ") : F(" TIEN TIM LINE "));
      Serial.print(dist);
      Serial.print(F(" xung"));
      printEyeMap();
      Serial.println();
    }
    return;
  }

  if (backupPhase) {
    float bpos = 0;
    bool bseen = readLine(bpos);                      // Thanh TRUOC (activeBar = 0)
    long dist = syncDist();
    bool right = false;
    for (uint8_t i = 0; i < EYES_PER_LINE; i++) if (eyeOn[i] && eyeIsRight(i)) right = true;
    if (dist < LF_BK_IGNORE_COUNTS) right = false;    // Con trong o xuat phat
    if (right) { if (seenCnt < 255) seenCnt++; } else seenCnt = 0;
    bool found = seenCnt >= LF_CONFIRM;
    if (!found && (dist >= LF_BK_MAX_COUNTS || now - backupStartMs >= LF_BACKUP_MAX_MS)) {
      Serial.print(F("[LF] LUI "));
      Serial.print(dist);
      Serial.print(F(" xung / "));
      Serial.print(now - backupStartMs);
      Serial.print(F(" ms KHONG THAY LINE O NUA PHAI"));
      printEyeMap();
      Serial.println();
      finishRun(F("lui qua xa chua thay line nua phai"));
      return;
    }
    if (!found) {
      driveFwd = false;
      uint8_t pwm = (dist >= LF_BK_SLOW_COUNTS) ? LF_BACKUP_SLOW_PWM : LF_BACKUP_PWM;
      if (!syncStep(now, -1, -1, pwm)) { finishRun(F("driver: chan bi khoa bao ve")); return; }
      if (!motorDriveCheck())          { finishRun(F("driver: chan IN doc lai sai (chap / qua tai)")); return; }
      if (LF_LOG_PERIODIC && now - lastPrintMs >= LF_PRINT_MS) {
        lastPrintMs = now;
        Serial.print(F("[LF] t="));
        Serial.print(now - runStartMs);
        Serial.print(dist < LF_BK_IGNORE_COUNTS ? F(" LUI (bo qua) ") : F(" LUI TIM LINE "));
        Serial.print(dist);
        Serial.print(F(" xung | v T="));
        Serial.print(syncV[0], 0);
        Serial.print(F(" P="));
        Serial.print(syncV[1], 0);
        Serial.print(F(" | PWM T="));
        Serial.print(curL);
        Serial.print(F(" P="));
        Serial.print(curR);
        printEyeMap();
        Serial.println();
      }
      return;
    }
    // Nua PHAI thanh TRUOC thay line -> PHANH -> XOAY PHAI TAI CHO toi khi mat giua thay line
    if (bseen) { curPos = lastPos = bpos; lastSeenMs = now; }
    backupPhase = false;
    motorBrake();
    curL = curR = 0;
    tgt[0] = tgt[1] = 0;
    driveFwd = true;
    driving = false;
    lostCnt = 0;
    turnPhase = true;
    turnStartMs = now;
    midCnt = 0;
    {
      long dl = -(encSnapL().count - bkStart[0]), dr = -(encSnapR().count - bkStart[1]);
      Serial.print(F("[LF] NUA PHAI THAY LINE sau "));
      Serial.print(dist);
      Serial.print(F(" xung lui ("));
      Serial.print(now - backupStartMs);
      Serial.print(F(" ms) | TRAI="));
      Serial.print(dl);
      Serial.print(F(" PHAI="));
      Serial.print(dr);
      Serial.print(F(" lech="));
      Serial.print(dl - dr);
      printEyeMap();
      Serial.println(F(" -> PHANH, XOAY PHAI tai cho"));
    }
    syncReset(now, LF_PIVOT_PWM);
    return;
  }

  if (turnPhase) {
    float tpos = 0;
    bool tseen = readLine(tpos);
    bool mid = false;
    for (uint8_t i = LF_MID_FIRST; i <= LF_MID_LAST; i++) if (eyeOn[i]) mid = true;
    if (mid) { if (midCnt < 255) midCnt++; } else midCnt = 0;
    if (midCnt >= LF_CONFIRM) {
      turnPhase = false;
      motorBrake();
      curL = curR = 0;
      tgt[0] = tgt[1] = 0;
      if (tseen) { curPos = lastPos = tpos; lastSeenMs = now; }
      seenCnt = LF_CONFIRM;                           // Chu ky sau bat dau bam line PID ngay
      lostCnt = 0;
      driving = false;
      Serial.print(F("[LF] MAT GIUA THAY LINE sau "));
      Serial.print(now - turnStartMs);
      Serial.print(F(" ms / "));
      Serial.print(syncDist());
      Serial.print(F(" xung xoay | vi tri="));
      Serial.print(curPos, 2);
      printEyeMap();
      if (oppAttack) {
        Serial.println(F(" -> NUT 6: TIEN bam line 1 doan cho xe nam thang, roi LUI sang tru DOI THU"));
        oppIgnorePos = (encSnapL().count + encSnapR().count) / 2;   // Lui qua cho nay moi nhan tru (cua doi thu)
        annoyAligning = true;
        annoyAlignL = encSnapL().count;
        annoyAlignR = encSnapR().count;
        return;
      }
      if (annoyActive) {
        Serial.println(F(" -> QUAY NHIEU: TIEN bam line 1 doan cho xe nam thang, roi LUI sang doi thu | MOC NHA o day"));
        annoyRefL = encSnapL().count;
        annoyRefR = encSnapR().count;
        annoyRefSet = true;
        annoyPostNear = obstPresent() && obstNear();
        annoyPosts = 0;
        postN = 0;
        annoyAligning = true;
        annoyAlignL = encSnapL().count;
        annoyAlignR = encSnapR().count;
        return;
      }
      Serial.println(F(" -> BAM LINE PID"));
      return;
    }
    if (now - turnStartMs >= LF_TURN_MAX_MS) {
      finishRun(F("xoay phai qua lau chua thay line o mat giua"));
      return;
    }
    driveFwd = true;
    if (!syncStep(now, +1, -1, LF_PIVOT_PWM)) { finishRun(F("driver: chan bi khoa bao ve")); return; }  // TRAI tien, PHAI lui
    if (!motorDriveCheck())                    { finishRun(F("driver: chan IN doc lai sai (chap / qua tai)")); return; }
    if (LF_LOG_PERIODIC && now - lastPrintMs >= LF_PRINT_MS) {
      lastPrintMs = now;
      Serial.print(F("[LF] t="));
      Serial.print(now - runStartMs);
      Serial.print(F(" XOAY PHAI "));
      Serial.print(syncDist());
      Serial.print(F(" xung | v T="));
      Serial.print(syncV[0], 0);
      Serial.print(F(" P="));
      Serial.print(syncV[1], 0);
      Serial.print(F(" | PWM T="));
      Serial.print(curL);
      Serial.print(F(" P="));
      Serial.print(curR);
      printEyeMap();
      Serial.println();
    }
    return;
  }

  if (searchPhase) {
    float spos = 0;
    bool sseen = readLine(spos);
    if (sseen) { if (seenCnt < 255) seenCnt++; curPos = lastPos = spos; lastSeenMs = now; }
    else seenCnt = 0;
    if (seenCnt >= LF_CONFIRM) {                      // Thay lai line -> PID ngay chu ky sau
      searchPhase = false;
      motorBrake();
      curL = curR = 0;
      driving = false;
      lostCnt = 0;
      Serial.print(F("[LF] THAY LAI LINE sau "));
      Serial.print(now - searchStartMs);
      Serial.print(F(" ms tim | vi tri="));
      Serial.print(curPos, 2);
      printEyeMap();
      Serial.println(F(" -> BAM LINE PID"));
      return;
    }
    // Chuyen giai doan tim
    unsigned long inStage = now - searchStageMs;
    if (searchStage == 0 && inStage >= LF_SEARCH_STRAIGHT_MS) {
      searchStage = 1; searchStageMs = now; syncReset(now, LF_PIVOT_PWM);
      Serial.println(F("[LF] Di thang chua thay -> XOAY PHAI tim line"));
    } else if (searchStage == 1 && inStage >= LF_SEARCH_MS) {
      searchStage = 2; searchStageMs = now; searchRight = !searchRight; syncReset(now, LF_PIVOT_PWM);
      Serial.print(F("[LF] Chua thay -> QUET NGUOC sang "));
      Serial.println(searchRight ? F("PHAI") : F("TRAI"));
    } else if (searchStage == 2 && inStage >= 2 * LF_SEARCH_MS) {
      searchPhase = false;
      motorsOff();
      curL = curR = 0;
      driving = false;
      Serial.println(F("[LF] TIM LINE THAT BAI (quet 2 ben) -> DUNG, cho line"));
      return;
    }
    bool ok;
    if (searchStage == 0) {
      ok = syncStep(now, activeBar == 0 ? 1 : -1, activeBar == 0 ? 1 : -1, LF_SEARCH_STRAIGHT_PWM);
    } else {
      // Xoay PHAI (than xe) = banh TRAI tien, PHAI lui. Thanh SAU (chay lui): dao chieu xoay de duoi xe
      // quet ve phia line (vi tri tinh theo than xe).
      bool rotRight = searchRight != (activeBar == 1);
      ok = rotRight ? syncStep(now, +1, -1, LF_PIVOT_PWM) : syncStep(now, -1, +1, LF_PIVOT_PWM);
    }
    if (!ok)                { finishRun(F("driver: chan bi khoa bao ve")); return; }
    if (!motorDriveCheck()) { finishRun(F("driver: chan IN doc lai sai (chap / qua tai)")); return; }
    if (LF_LOG_PERIODIC && now - lastPrintMs >= LF_PRINT_MS) {
      lastPrintMs = now;
      Serial.print(F("[LF] t="));
      Serial.print(now - runStartMs);
      Serial.print(searchStage == 0 ? F(" TIM LINE: di thang") : (searchRight ? F(" TIM LINE: xoay PHAI") : F(" TIM LINE: xoay TRAI")));
      printEyeMap();
      Serial.println();
    }
    return;
  }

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
    rampStartMs = now;
    pidReset(curPos, now);
    wheelReset(now);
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
        // MAT LINE -> TIM LAI: xoay ve phia line vua mat (giua -> di thang roi xoay PHAI)
        driving = false;
        searchPhase = true;
        searchStartMs = searchStageMs = now;
        seenCnt = 0;
        if (fabsf(lastPos) < LF_SEARCH_CENTER) { searchStage = 0; searchRight = true; }
        else { searchStage = 1; searchRight = lastPos > 0; }
        syncReset(now, searchStage == 0 ? LF_SEARCH_STRAIGHT_PWM : LF_PIVOT_PWM);
        Serial.print(F("[LF] MAT LINE (vi tri cuoi="));
        Serial.print(lastPos, 2);
        Serial.print(F(") -> TIM LAI: "));
        Serial.println(searchStage == 0 ? F("di thang roi xoay PHAI") : (searchRight ? F("xoay PHAI") : F("xoay TRAI")));
        return;
      }
    } else {
      if (now - lastSeenMs >= LF_LOST_MS) { finishRun(F("mat line")); return; }
      // Vua mat line: lech nhieu -> quay manh ve phia vua thay; dang o giua -> di thang
      if (lastPos < -0.5f)     curPos = -3.5f;
      else if (lastPos > 0.5f) curPos = 3.5f;
      else                     curPos = 0.0f;
    }
  }

  bool obstHold = driving && obstacleStep(now);
  if (driving && !obstHold) {
    // PID: line lech TRAI (pos < 0) -> banh trai cham, banh phai nhanh -> re trai
    float corr = pidStep(curPos, seen, now);
    // Tang toc tu tu sau khi bat line: he so LF_RAMP_MIN -> 1 trong LF_RAMP_MS
    float ramp = 1.0f;
    if (now - rampStartMs < LF_RAMP_MS) ramp = LF_RAMP_MIN + (1.0f - LF_RAMP_MIN) * (now - rampStartMs) / (float)LF_RAMP_MS;
    if (LF_FOLLOW_PWM_MODE) {
      // PWM truc tiep: nen 204 (80%), vao cua giam toi LF_FOLLOW_MIN_PWM
      float basePwm = (annoyActive && activeBar == 1) ? (blockPhase == 2 ? LF_BLOCK_CREEP_PWM : LF_ANNOY_REV_PWM)
                    : (homeIgnore ? LF_HOME_PWM : cruisePwm());
      // Tien ve SAN MINH (da toi gan DIEM 1 theo encoder) -> toi da LF_OWN_PWM cho dung tru chuan
      if (activeBar == 0 && annoyEnabled && annoyRefSet && pingKnown[1] && basePwm > LF_OWN_PWM) {
        long own = pingPos[1] - (annoyRefL + annoyRefR) / 2 - LF_OWN_SIDE_MARGIN;   // Theo moc annoyNet
        if (annoyNet() >= own) {
          if (!ownSideLogged) {
            ownSideLogged = true;
            Serial.println(F("[LF] VAO SAN MINH (gan DIEM 1) -> giam toc 80% de dung tru chuan"));
          }
          basePwm = LF_OWN_PWM;
        }
      }
      if (oppAttack) basePwm = annoyAligning ? followPwm : (oppIgnore ? LF_ANNOY_REV_PWM : LF_ATTACK_PWM);   // San minh nhanh, san doi thu chuan
      // Sap toi DIEM tiep theo (da biet hoac du doan theo diem 1..3) -> cham lai cho laser bat chuan
      if (activeBar == 0 && annoyEnabled && !annoyActive && !oppAttack && basePwm > LF_APPROACH_PWM) {
        long pred;
        if (predictPoint(pointNo + 1, pred)) {
          long d = pred - (encSnapL().count + encSnapR().count) / 2;
          if (d < LF_PRED_APPROACH_COUNTS) basePwm = LF_APPROACH_PWM;
        }
      }
      float base = basePwm * (1.0f - curveSlow * fabsf(curPos) / 3.5f);
      base *= ramp;
      if (base < LF_FOLLOW_MIN_PWM) base = LF_FOLLOW_MIN_PWM;
      curBaseSpd = base;
      float l = base * (1.0f + circleFF) + corr;     // Vong tron: banh PHAI (trong vong) cham hon, ca 2 chieu
      float r = base * (1.0f - circleFF) - corr;
      // Toc do toi da: 1 banh vuot 255 -> GIAM banh kia cung luong do (giu nguyen do chenh = luc lai),
      // khong cat mat phan PID (truoc day cat -> xe vang line o toc do cao roi phai tim line cham)
      if (l > PWM_MAX_DRIVE) { r -= l - PWM_MAX_DRIVE; l = PWM_MAX_DRIVE; }
      if (r > PWM_MAX_DRIVE) { l -= r - PWM_MAX_DRIVE; r = PWM_MAX_DRIVE; }
      curL = (uint8_t)constrain(l, 0.0f, (float)PWM_MAX_DRIVE);
      curR = (uint8_t)constrain(r, 0.0f, (float)PWM_MAX_DRIVE);
      tgt[0] = tgt[1] = 0;
      wheelMeasure(now);                              // Chi de in toc do
    } else {
      // Vao cua (|e| lon) -> giam toc do nen de cham lai, de bam
      float base = LF_BASE_SPEED * (1.0f - curveSlow * fabsf(curPos) / 3.5f);
      base *= ramp;
      if (base < LF_MIN_SPEED) base = LF_MIN_SPEED;
      curBaseSpd = base;
      tgt[0] = constrain(base * (1.0f + circleFF) + corr, 0.0f, LF_MAX_SPEED);
      tgt[1] = constrain(base * (1.0f - circleFF) - corr, 0.0f, LF_MAX_SPEED);
      wheelStep(now);
    }
    driveFwd = (activeBar == 0);
    if (!motorDriveLRDir(curL, curR, driveFwd)) { finishRun(F("driver: chan bi khoa bao ve")); return; }
    if (!motorDriveCheck())        { finishRun(F("driver: chan IN doc lai sai (chap / qua tai)")); return; }

    // Quay nhieu: da tien du xa va line o giua thanh TRUOC (xe nam thang) -> doi sang thanh SAU, LUI
    if ((annoyActive || oppAttack) && annoyAligning && activeBar == 0) {
      long fwd = ((encSnapL().count - annoyAlignL) + (encSnapR().count - annoyAlignR)) / 2;
      bool centered = seen && fabsf(curPos) < LF_ANNOY_ALIGN_POS;
      if (fwd >= LF_ANNOY_ALIGN_COUNTS && (centered || fwd >= 3 * LF_ANNOY_ALIGN_COUNTS)) {
        annoyAligning = false;
        Serial.print(F("[LF] Xe da nam thang (tien "));
        Serial.print(fwd);
        Serial.print(F(" xung, vi tri="));
        Serial.print(curPos, 2);
        Serial.println(F(") -> LUI bam line (thanh SAU) sang doi thu, bo qua tru"));
        switchBar(1, now);
        return;
      }
    }

    if (now - driveStartMs >= LF_STALL_CHECK_MS && now - winMs >= LF_STALL_WINDOW_MS) {
      EncSnap l = encSnapL(), r = encSnapR();
      long moved = labs(l.count - winL) + labs(r.count - winR);
      winL = l.count;
      winR = r.count;
      winMs = now;
      if (moved < LF_STALL_MIN_COUNTS) { finishRun(F("encoder: banh khong quay (ket / mat nguon 12V?)")); return; }
    }
  }

  if (LF_LOG_PERIODIC && now - lastPrintMs >= LF_PRINT_MS) {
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
    if (obstHold) {
      Serial.print(F(" GIU LOAD PORT "));
      Serial.print((now - obstPauseMs) / 1000);
      Serial.print(F(" s | R1: "));
      if (!r1Valid()) Serial.print(F("MAT SONG"));
      else Serial.print(r1Holding() ? F("dang cam WIP") : F("khong cam"));
    } else if (driving) {
      Serial.print(F(" QUAY vi tri="));
      Serial.print(curPos, 2);
      if (!seen) Serial.print(F("(mat)"));
    } else {
      Serial.print(F(" DUNG cho line"));
    }
    if (driving) {
      Serial.print(F(" | nen="));
      Serial.print(curBaseSpd, 0);
      Serial.print(F(" pid p="));
      Serial.print(pidP, 1);
      Serial.print(F(" i="));
      Serial.print(pidI, 1);
      Serial.print(F(" d="));
      Serial.print(pidD, 1);
      Serial.print(F(" | muc tieu T="));
      Serial.print(tgt[0], 0);
      Serial.print(F(" P="));
      Serial.print(tgt[1], 0);
    }
    if (obstPresent()) {
      int mm = obstDistanceMm();
      Serial.print(F(" | kc="));
      if (mm < 0) Serial.print('-'); else Serial.print(mm);
      if (!obstArmed) Serial.print(F("(bo qua)"));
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

// ---------------- Nut D40 / D42 / D44 ----------------
// Chay lai ngay (servo ve 840 CUNG LUC), bo qua vat can vua dung cho toi khi da di qua.
static void resumeDriving(unsigned long now) {
  if (obstPausing) runStartMs += now - obstPauseMs;   // Thoi gian dung o vat can khong tinh vao gioi han
  obstPausing = false;
  servoWriteUs(SERVO_PULSE_RUN);
  obstArmed = false;
  skipRearm = false;
  obstClearSince = 0;
  obstResumeL = encSnapL().count;
  obstResumeR = encSnapR().count;
  pidReset(curPos, now);
  wheelReset(now);
  rampStartMs = now;                                  // Tang toc tu tu sau khi di tiep
  driveStartMs = winMs = now;
  winL = obstResumeL;
  winR = obstResumeR;
}

bool lfAtObstacle() { return lfState == LF_RUNNING && (obstPausing || sonarHolding); }

// D40 sau khi dung vi sieu am: chay tiep DUNG giai doan dang do (lui / cua / bam line)
static void resumeFromSonar(unsigned long now) {
  unsigned long held = now - sonarHoldMs;
  sonarHolding = false;
  sonarReset();
  runStartMs += held;                                 // Thoi gian dung khong tinh vao gioi han
  backupStartMs += held;
  turnStartMs += held;
  lastSeenMs = now;
  pidReset(curPos, now);
  wheelReset(now);
  rampStartMs = now;                                  // Tang toc tu tu sau khi di tiep
  if (backupPhase || turnPhase || searchPhase || fwdStartPhase) syncResume(now);
  driveStartMs = winMs = now;
  winL = encSnapL().count;
  winR = encSnapR().count;
}

void lfAnnoyReturn() {
  if (lfState == LF_RUNNING && annoyActive) annoyReturn(millis(), F("Lenh Q (gia lap R1 gap)"));
  else Serial.println(F("[LF] Q: khong o che do quay nhieu."));
}

void lfContinue() {
  if (lfState == LF_RUNNING && sonarHolding) {
    resumeFromSonar(millis());
    Serial.println(F("[LF] D40: DI TIEP sau sieu am"));
    if (obstPausing) Serial.println(F("[LF] (van dang dung o vat can laser -> nhan D40 lan nua)"));
  } else if (lfState == LF_RUNNING && obstPausing) {
    resumeDriving(millis());
    Serial.print(F("[LF] D40: DI TIEP ("));
    Serial.print(activeBar == 0 ? F("TIEN") : F("LUI"));
    Serial.println(F("), servo ve 840 us"));
  } else if (lfState == LF_RUNNING) {
    Serial.println(F("[LF] D40: dang chay roi."));
  } else {
    Serial.println(F("[LF] D40: dang dung -> lui toi khi thay line roi bam line TRUOC"));
    lfStart(true);
  }
}

bool lfGo(uint8_t bar) {
  if (bar == 1 && LF_ONE_DIRECTION) {
    Serial.println(F("[LF] D42 (LUI) DA TAT: robot chi di 1 chieu tren track (LF_ONE_DIRECTION)."));
    return false;
  }
  if (bar == 1 && !REAR_LINE_ENABLED) {
    Serial.println(F("[LF] Thanh SAU dang tat -> khong lui duoc."));
    return false;
  }
  if ((cals[bar].flags & HAS_BOTH) != HAS_BOTH || validCount(bar) < LF_MIN_VALID_EYES) {
    Serial.print(F("[LF] TU CHOI "));
    Serial.print(bar == 0 ? F("TIEN") : F("LUI"));
    Serial.print(F(": thanh "));
    Serial.print(barLabel(bar));
    Serial.print(F(" chua lay mau du (nut D"));
    Serial.print(bar == 0 ? BUTTON_LEARN : BUTTON_LEARN_REAR);
    Serial.println(F(": DEN roi TRANG)."));
    return false;
  }
  if (lfState == LF_RUNNING) {
    unsigned long now = millis();
    bool wasHeld = obstPausing;
    backupPhase = false;                              // Dang lui / cua dau luot -> bo, doi huong ngay
    fwdStartPhase = false;
    turnPhase = false;
    searchPhase = false;
    sonarHolding = false;
    sonarReset();
    activeBar = bar;                                  // Doi huong ngay
    primeFilter();
    float pos = 0;
    if (currentPos(pos)) curPos = lastPos = pos;
    driving = false;                                  // Cho thay line o thanh moi (LF_CONFIRM chu ky)
    seenCnt = lostCnt = 0;
    motorsOff();
    if (wasHeld) resumeDriving(now);
    else { servoWriteUs(SERVO_PULSE_RUN); pidReset(curPos, now); wheelReset(now); }
    Serial.print(F("[LF] "));
    Serial.print(bar == 0 ? F("D44: DI TIEN (thanh TRUOC)") : F("D42: DI LUI (thanh SAU)"));
    Serial.println(wasHeld ? F(", servo ve 840 us") : F(""));
    return true;
  }
  if (lfState != LF_IDLE) return false;               // Dang lay mau: nguoi goi da stopAll truoc
  activeBar = bar;
  Serial.print(F("[LF] "));
  Serial.println(bar == 0 ? F("D44: DI TIEN (thanh TRUOC)") : F("D42: DI LUI (thanh SAU)"));
  lfStart(false);
  return true;
}

// ---------------- Lenh I: do quang lui tren san ----------------
// Lui CHAM thang (dong bo), in so xung + mat thay den moi 100 ms. Dung: go S / het LF_MEASURE_MAX_MS.
void lfMeasureBackup() {
  if ((cals[0].flags & HAS_BOTH) != HAS_BOTH || validCount(0) < LF_MIN_VALID_EYES) {
    Serial.println(F("[DO] TU CHOI: thanh TRUOC chua lay mau du (nut D48: DEN roi TRANG)."));
    return;
  }
  if (sideFault(true) || sideFault(false)) {
    Serial.println(F("[DO] TU CHOI: chan driver dang bi khoa bao ve (xem G)."));
    return;
  }
  activeBar = 0;
  primeFilter();
  unsigned long t0 = millis(), lastCtl = t0, lastP = t0;
  syncReset(t0, LF_BACKUP_SLOW_PWM);
  Serial.print(F("[DO] LUI CHAM (PWM "));
  Serial.print(LF_BACKUP_SLOW_PWM);
  Serial.println(F(") - in so xung + mat thay den (#). Go S de dung. Ghi lai: luc RA KHOI o xuat phat"));
  Serial.println(F("[DO] va luc NUA PHAI cham vach -> dat LF_BK_IGNORE_COUNTS / LF_BK_SLOW_COUNTS / LF_BK_MAX_COUNTS."));
  bool stopped = false;
  while (millis() - t0 < LF_MEASURE_MAX_MS) {
    if (Serial.available() && toupper(Serial.peek()) == 'S') { stopped = true; break; }
    unsigned long now = millis();
    if (now - lastCtl >= LF_PERIOD_MS) {
      lastCtl = now;
      float p;
      readLine(p);
      if (!syncStep(now, -1, -1, LF_BACKUP_SLOW_PWM)) break;
    }
    if (now - lastP >= 100) {
      lastP = now;
      Serial.print(F("[DO] "));
      Serial.print(syncDist());
      Serial.print(F(" xung"));
      printEyeMap();
      bool right = false, left = false;
      for (uint8_t i = 0; i < EYES_PER_LINE; i++) if (eyeOn[i]) { if (eyeIsRight(i)) right = true; else left = true; }
      if (right) Serial.print(F("  <- NUA PHAI thay den"));
      if (left)  Serial.print(F("  <- nua TRAI thay den"));
      Serial.println();
    }
  }
  motorBrake();
  delay(300);
  motorsOff();
  Serial.print(F("[DO] "));
  Serial.print(stopped ? F("DUNG (S)") : F("HET GIO"));
  Serial.print(F(" | tong lui "));
  Serial.print(syncDist());
  Serial.println(F(" xung"));
}

// ---------------- Chinh PID luc chay (lenh Serial) ----------------
void lfPrintTune() {
  Serial.print(F("[PID] KP="));
  Serial.print(PID_KP, 2);
  Serial.print(F(" KI="));
  Serial.print(PID_KI, 2);
  Serial.print(F(" KD="));
  Serial.print(PID_KD, 2);
  if (LF_FOLLOW_PWM_MODE) {
    Serial.print(F(" | PWM nen V="));
    Serial.print(followPwm);
  }
  Serial.print(F(" | giam toc cua KC="));
  Serial.print(curveSlow, 2);
  Serial.print(F(" | bu vong tron KF="));
  Serial.print(circleFF, 3);
  Serial.print(F(" | lech cho dung tru KO="));
  Serial.print(portOffset);
  Serial.print(F(" (tien) KB="));
  Serial.print(portOffsetRev);
  Serial.print(F(" (lui)"));
  Serial.print(F(" | thanh SAU dao="));
  Serial.print(rearRev ? F("true") : F("false"));
  Serial.println(F("   (chi RAM - bao lai de ghi vao config.h)"));
}

void lfTune(char what, float v) {
  if (v < 0 && what != 'F' && what != 'O' && what != 'B') v = 0;
  switch (what) {
    case 'R':
      rearRev = !rearRev;
      Serial.print(F("[PID] Dao chieu PID thanh SAU -> LF_REAR_EYES_REVERSED = "));
      Serial.println(rearRev ? F("true") : F("false"));
      break;
    case 'P': PID_KP = v; break;
    case 'I': PID_KI = v; iTerm = 0; break;
    case 'D': PID_KD = v; break;
    case 'C': curveSlow = v > 0.95f ? 0.95f : v; break;
    case 'O': portOffset = (long)v; break;            // Xung, am = dung lui lai
    case 'B': portOffsetRev = (long)v; break;         // Nhu KO nhung khi dung luc LUI
    case 'F': circleFF = v > 0.4f ? 0.4f : (v < -0.4f ? -0.4f : v); break;   // Am = banh TRAI cham hon
    case 'V':
      if (v > PWM_MAX_DRIVE) v = PWM_MAX_DRIVE;
      if (v < LF_FOLLOW_MIN_PWM) v = LF_FOLLOW_MIN_PWM;
      followPwm = (uint8_t)(v + 0.5f);
      break;
  }
  lfPrintTune();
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
  printCalTable(0);
  if (REAR_LINE_ENABLED) printCalTable(1);
  Serial.print(F("[LF] D50: lui toi khi thanh TRUOC thay line (toi da "));
  Serial.print(LF_BACKUP_MAX_MS / 1000.0f, 1);
  Serial.println(F(" s) roi bam line"));
  if ((cals[activeBar].flags & HAS_BOTH) == HAS_BOTH && validCount(activeBar) > 0 && lfState == LF_IDLE) {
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
  if (lfState == LF_RUNNING && sonarHolding) Serial.println(F("KHOA BANH (sieu am) - het vat tu di tiep"));
  else if (lfState == LF_RUNNING && backupPhase) Serial.println(F("DANG LUI dau luot"));
  else if (lfState == LF_RUNNING && searchPhase) Serial.println(F("DANG TIM LAI LINE"));
  else if (lfState == LF_RUNNING && turnPhase) Serial.println(F("DANG CUA PHAI tim line o mat giua"));
  else if (lfState == LF_RUNNING) Serial.println(driving ? F("DANG CHAY (banh quay)") : F("DANG CHAY (dung cho line)"));
  else if (lfState == LF_CAL_BLACK) Serial.println(F("DANG LAY MAU DEN"));
  else if (lfState == LF_CAL_WHITE) Serial.println(F("DANG LAY MAU TRANG"));
  else if (lfCalNextIsWhite(whitePendingBar)) {
    Serial.print(F("DUNG - cho buoc TRANG thanh "));
    Serial.print(barLabel(whitePendingBar));
    Serial.print(F(" (nhan D"));
    Serial.print(whitePendingBar == 0 ? BUTTON_LEARN : BUTTON_LEARN_REAR);
    Serial.println(')');
  }
  else Serial.println(F("DUNG"));
}
