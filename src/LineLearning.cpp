#include "LineLearning.h"
#include <EEPROM.h>
#include <stddef.h>
#include "config.h"
#include "LineSensor.h"
#include "Encoder.h"
#include "Motor.h"

// ============================================================================
// HOC MAU LINE BANG 2 NUT + SO KHOP + CHAY THU AN TOAN
// ============================================================================
enum LearnState : uint8_t { ST_DISARMED, ST_ARMED, ST_LEARNING, ST_FAULT };
static LearnState state = ST_DISARMED;

static const uint8_t BAR_FRONT = 0;
static const uint8_t BAR_REAR  = 1;

// Mau tham chieu da hoc (RAM; mau VALID duoc luu them vao EEPROM, nap lai khi khoi dong)
struct LinePattern {
  bool     valid;
  uint16_t samples;
  float    mean[EYES_PER_LINE];
  float    stdv[EYES_PER_LINE];
  float    tol[EYES_PER_LINE];     // Dung sai chuan hoa tung mat
  int      mn[EYES_PER_LINE];
  int      mx[EYES_PER_LINE];
};
static LinePattern pattern[2];
static bool fromEeprom[2] = {false, false};   // Mau hien tai duoc nap tu EEPROM (khong phai vua hoc)

// Dung sai chuan hoa 1 mat - tinh tu thong so hien tai trong config.h
static float tolFor(float mean, float stdv) {
  float t = MATCH_SIGMA_K * stdv;
  float r = MATCH_REL_TOL * mean;
  if (r > t) t = r;
  if (MATCH_MIN_TOL_ADC > t) t = MATCH_MIN_TOL_ADC;
  return t;
}

// ---------------- Luu / nap mau EEPROM ----------------
struct StoredPattern {
  uint16_t magic;
  uint8_t  version;
  uint8_t  bar;
  uint8_t  eyes;
  uint16_t samples;
  float    mean[EYES_PER_LINE];
  float    stdv[EYES_PER_LINE];
  int16_t  mn[EYES_PER_LINE];
  int16_t  mx[EYES_PER_LINE];
  uint16_t check;                  // Fletcher-16 cua moi byte phia truoc
};
static_assert(sizeof(StoredPattern) <= (size_t)EEPROM_PATTERN_STRIDE, "StoredPattern lon hon vung EEPROM");
static_assert(EEPROM_PATTERN_ADDR + 2 * EEPROM_PATTERN_STRIDE <= 4096, "Vuot dung luong EEPROM Mega");

static uint16_t fletcher16(const uint8_t *data, size_t len) {
  uint16_t s1 = 0, s2 = 0;
  for (size_t i = 0; i < len; i++) {
    s1 = (s1 + data[i]) % 255;
    s2 = (s2 + s1) % 255;
  }
  return (uint16_t)((s2 << 8) | s1);
}

static int eepromAddr(uint8_t bar) { return EEPROM_PATTERN_ADDR + bar * EEPROM_PATTERN_STRIDE; }

static void savePatternToEeprom(uint8_t bar) {
  StoredPattern s;
  memset(&s, 0, sizeof(s));
  s.magic = EEPROM_PATTERN_MAGIC;
  s.version = EEPROM_PATTERN_VERSION;
  s.bar = bar;
  s.eyes = EYES_PER_LINE;
  s.samples = pattern[bar].samples;
  for (uint8_t i = 0; i < EYES_PER_LINE; i++) {
    s.mean[i] = pattern[bar].mean[i];
    s.stdv[i] = pattern[bar].stdv[i];
    s.mn[i]   = pattern[bar].mn[i];
    s.mx[i]   = pattern[bar].mx[i];
  }
  s.check = fletcher16((const uint8_t *)&s, offsetof(StoredPattern, check));
  EEPROM.put(eepromAddr(bar), s);                       // put() chi ghi byte thay doi (update)
}

// 0 = khong co mau luu, 1 = nap OK, 2 = du lieu loi / khong hop le
static uint8_t loadPatternFromEeprom(uint8_t bar) {
  StoredPattern s;
  EEPROM.get(eepromAddr(bar), s);
  if (s.magic != EEPROM_PATTERN_MAGIC) return 0;
  if (s.version != EEPROM_PATTERN_VERSION || s.bar != bar || s.eyes != EYES_PER_LINE) return 2;
  if (s.check != fletcher16((const uint8_t *)&s, offsetof(StoredPattern, check))) return 2;
  if (s.samples < LEARN_MIN_SAMPLES) return 2;
  LinePattern p;
  p.samples = s.samples;
  for (uint8_t i = 0; i < EYES_PER_LINE; i++) {
    // Kiem tra lai bang cung tieu chi VALID cua luc hoc
    if (!(s.stdv[i] >= 0.0f && s.stdv[i] <= LEARN_MAX_STD_ADC)) return 2;   // cung loai NaN
    if (!(s.mean[i] >= LEARN_MIN_MEAN_ADC && s.mean[i] <= LEARN_MAX_MEAN_ADC)) return 2;
    if (s.mx[i] - s.mn[i] > LEARN_MAX_SPAN_ADC || s.mx[i] < s.mn[i]) return 2;
    p.mean[i] = s.mean[i];
    p.stdv[i] = s.stdv[i];
    p.mn[i] = s.mn[i];
    p.mx[i] = s.mx[i];
    p.tol[i] = tolFor(p.mean[i], p.stdv[i]);
  }
  p.valid = true;
  pattern[bar] = p;
  fromEeprom[bar] = true;
  return 1;
}

// Theo doi so khop tung thanh
struct BarMonitor {
  bool    matched;                 // Da xac nhan MATCH (sau MATCH_CONFIRM_FRAMES)
  uint8_t hit, miss;               // So khung lien tiep dung / sai
  bool    haveData;
  bool    frameMatch;
  float   maxErr;
  int     cur[EYES_PER_LINE];
  float   err[EYES_PER_LINE];
};
static BarMonitor monitor[2];
static unsigned long lastMonitor = 0;

// Nut nhan (INPUT_PULLUP: nha = HIGH, nhan = LOW)
struct Button {
  uint8_t pin;
  bool stable;                     // Muc da chong doi
  bool lastRaw;
  unsigned long lastChange;
};
const uint8_t NUM_BUTTONS = 8;               // D40/D42/D44 la chan tin hieu R1, khong con la nut
static Button buttons[NUM_BUTTONS] = {
  {BUTTON_LEARN,      true, true, 0},   // 0: lay mau den / trang line TRUOC
  {BUTTON_RUN,        true, true, 0},   // 1: chay / dung bam line
  {BUTTON_LEARN_REAR, true, true, 0},   // 2: lay mau den / trang line SAU
  {BUTTON_START_P2,   true, true, 0},   // 3: NUT 2 - chay, bo qua diem 1 -> diem 2
  {BUTTON_START_P3,   true, true, 0},   // 4: NUT 3 -> diem 3
  {BUTTON_START_P4,   true, true, 0},   // 5: NUT 4 -> diem 4
  {BUTTON_START_P5,   true, true, 0},   // 6: NUT 5 -> diem 5
  {BUTTON_START_OPP,  true, true, 0},   // 7: NUT 6 -> tru doi thu
};
static const char *const BUTTON_NAMES[NUM_BUTTONS] = {
  "lay mau line TRUOC", "chay/dung bam line", "lay mau line SAU", "NUT 1: chay bo qua diem 1 -> diem 2",
  "NUT 3: chay toi diem 3", "NUT 4: chay toi diem 4", "NUT 5: chay toi diem 5", "NUT 6: sang chiem tru doi thu"
};

// Tich luy khi hoc mau (lay chenh lech so voi mau dau de tong binh phuong nho, chinh xac)
static uint8_t learnBar = BAR_FRONT;
static unsigned long learnStartMs = 0;
static uint16_t accN = 0;
static int   accFirst[EYES_PER_LINE];
static long  accSum[EYES_PER_LINE];
static float accSumSq[EYES_PER_LINE];
static int   accMin[EYES_PER_LINE], accMax[EYES_PER_LINE];

// Chay thu tu dong
static bool autoRunning = false;
static bool waitForLoss = false;   // Da chay vi mau hien tai -> can mat MATCH (hoac lenh A) moi chay lai
static unsigned long autoStart = 0, autoWinT = 0;
static EncSnap autoStartL, autoStartR;
static long autoWinL = 0, autoWinR = 0;

// In trang thai khi co thay doi
static uint8_t lastStatusKey = 0xFF;

static const __FlashStringHelper *barTag(uint8_t bar) {
  return bar == BAR_FRONT ? F("[LEARN FRONT] ") : F("[LEARN REAR] ");
}

static const __FlashStringHelper *stateName() {
  switch (state) {
    case ST_ARMED:    return F("ARMED");
    case ST_LEARNING: return F("LEARNING");
    case ST_FAULT:    return F("FAULT");
    default:          return F("DISARMED");
  }
}

static bool anyPatternValid() { return pattern[BAR_FRONT].valid || pattern[BAR_REAR].valid; }
static bool combinedMatch()   { return monitor[BAR_FRONT].matched || monitor[BAR_REAR].matched; }

static void resetMonitor(uint8_t bar) {
  monitor[bar].matched = false;
  monitor[bar].hit = 0;
  monitor[bar].miss = 0;
  monitor[bar].haveData = false;
  monitor[bar].frameMatch = false;
  monitor[bar].maxErr = 0;
}

// ---------------- In trang thai ----------------
static void printBarLine(uint8_t bar) {
  Serial.print(bar == BAR_FRONT ? F("FRONT: ") : F("REAR: "));
  if (!pattern[bar].valid) {
    Serial.println(F("NO MATCH (chua co mau hop le)"));
    return;
  }
  Serial.print(monitor[bar].matched ? F("MATCH") : F("NO MATCH"));
  if (monitor[bar].haveData) {
    Serial.print(F(" (sai so chuan hoa lon nhat = "));
    Serial.print(monitor[bar].maxErr, 2);
    Serial.print(')');
  }
  Serial.println();
}

static void printStatusBlock() {
  Serial.println(F("---- LINE PATTERN ----"));
  printBarLine(BAR_FRONT);
  printBarLine(BAR_REAR);
  Serial.print(F("MOTOR: "));
  Serial.println(autoRunning ? F("RUN") : F("STOP"));
  Serial.print(F("STATE: "));
  Serial.println(stateName());
}

static void printStatusIfChanged() {
  if (!anyPatternValid() && state == ST_DISARMED) return;   // Chua hoc gi: giu im lang nhu firmware cu
  uint8_t key = (monitor[BAR_FRONT].matched ? 1 : 0) | (monitor[BAR_REAR].matched ? 2 : 0) |
                (autoRunning ? 4 : 0) | ((uint8_t)state << 3) |
                (pattern[BAR_FRONT].valid ? 0x40 : 0) | (pattern[BAR_REAR].valid ? 0x80 : 0);
  if (key == lastStatusKey) return;
  lastStatusKey = key;
  printStatusBlock();
}

// ---------------- Nut nhan ----------------
void learnInit() {
  resetMonitor(BAR_FRONT);
  resetMonitor(BAR_REAR);
  if (!BUTTONS_ENABLED) return;                // Nut chua noi: khong cau hinh chan nao
  for (uint8_t i = 0; i < NUM_BUTTONS; i++) {
    pinMode(buttons[i].pin, INPUT_PULLUP);
  }
  delayMicroseconds(50);                       // Cho dien tro keo len on dinh
  unsigned long now = millis();
  for (uint8_t i = 0; i < NUM_BUTTONS; i++) {
    bool raw = digitalRead(buttons[i].pin) == HIGH;
    buttons[i].stable = raw;                   // Dang giu nut luc reset -> khong tinh la 1 lan nhan
    buttons[i].lastRaw = raw;
    buttons[i].lastChange = now;
  }
}

int8_t learnPollButtons(unsigned long now) {
  if (!BUTTONS_ENABLED) return -1;
  int8_t event = -1;
  for (uint8_t i = 0; i < NUM_BUTTONS; i++) {
    Button &b = buttons[i];
    bool raw = digitalRead(b.pin) == HIGH;
    if (raw != b.lastRaw) {                    // Muc thay doi -> bat dau dem chong doi lai
      b.lastRaw = raw;
      b.lastChange = now;
    } else if (raw != b.stable && now - b.lastChange >= BUTTON_DEBOUNCE_MS) {
      b.stable = raw;                          // Muc moi da on dinh du lau
      if (!raw && event < 0) event = (int8_t)i;   // Chi canh NHAN (HIGH -> LOW) tao su kien
    }
  }
  return event;
}

bool learnIsLearning() { return state == ST_LEARNING; }

void learnIgnorePress(bool front) {
  Serial.print(F("[LEARN] Dang hoc "));
  Serial.print(learnBar == BAR_FRONT ? F("LINE TRUOC") : F("LINE SAU"));
  Serial.print(F(" -> bo qua nut D"));
  Serial.println(front ? BUTTON_LEARN : BUTTON_RUN);
}

// ---------------- Hoc mau ----------------
void learnStart(bool front) {
  learnBar = front ? BAR_FRONT : BAR_REAR;
  accN = 0;
  for (uint8_t i = 0; i < EYES_PER_LINE; i++) {
    accSum[i] = 0;
    accSumSq[i] = 0;
    accMin[i] = 1023;
    accMax[i] = 0;
  }
  state = ST_LEARNING;
  learnStartMs = millis();
  Serial.print(barTag(learnBar));
  Serial.print(F("START "));
  Serial.print(LEARN_MS);
  Serial.print(F(" ms (nut D"));
  Serial.print(front ? BUTTON_LEARN : BUTTON_RUN);
  Serial.print(front ? F(", A8..A15)") : F(", A0..A7)"));
  Serial.println(F(" - dong co da dung, giu robot dung yen"));
}

static void finishLearning(unsigned long now) {
  const uint8_t bar = learnBar;
  LinePattern cand;
  cand.samples = accN;
  bool ok = accN >= LEARN_MIN_SAMPLES;

  Serial.print(barTag(bar));
  Serial.print(F("So mau = "));
  Serial.print(accN);
  Serial.print(F(" trong "));
  Serial.print(now - learnStartMs);
  Serial.println(F(" ms"));

  for (uint8_t i = 0; i < EYES_PER_LINE; i++) {
    float n = accN > 0 ? (float)accN : 1.0f;
    float dMean = accSum[i] / n;                       // Trung binh cua (x - mau dau)
    float var = accSumSq[i] / n - dMean * dMean;
    if (var < 0) var = 0;
    cand.mean[i] = accFirst[i] + dMean;
    cand.stdv[i] = sqrt(var);
    cand.mn[i] = accMin[i];
    cand.mx[i] = accMax[i];
    cand.tol[i] = tolFor(cand.mean[i], cand.stdv[i]);

    bool eyeOk = true;
    Serial.print(barTag(bar));
    Serial.print('S');
    Serial.print(i + 1);
    Serial.print(F(": tb="));
    Serial.print(cand.mean[i], 1);
    Serial.print(F(" lech chuan="));
    Serial.print(cand.stdv[i], 1);
    Serial.print(F(" min="));
    Serial.print(cand.mn[i]);
    Serial.print(F(" max="));
    Serial.print(cand.mx[i]);
    Serial.print(F(" dung sai="));
    Serial.print(cand.tol[i], 1);
    if (accN == 0) {
      eyeOk = false;
    } else {
      if (cand.stdv[i] > LEARN_MAX_STD_ADC) { Serial.print(F("  <- lech chuan qua lon")); eyeOk = false; }
      if (cand.mx[i] - cand.mn[i] > LEARN_MAX_SPAN_ADC) { Serial.print(F("  <- MAX-MIN qua lon")); eyeOk = false; }
      if (cand.mean[i] < LEARN_MIN_MEAN_ADC || cand.mean[i] > LEARN_MAX_MEAN_ADC) {
        Serial.print(F("  <- muc bat thuong (ho day/bao hoa?)"));
        eyeOk = false;
      }
    }
    if (!eyeOk) ok = false;
    Serial.println();
  }

  Serial.print(barTag(bar));
  if (ok) {
    cand.valid = true;
    pattern[bar] = cand;
    fromEeprom[bar] = false;
    resetMonitor(bar);
    savePatternToEeprom(bar);
    Serial.print(F("VALID -> da luu mau moi (RAM + EEPROM, kiem tra doc lai: "));
    Serial.println(loadPatternFromEeprom(bar) == 1 ? F("OK)") : F("LOI!)"));
    fromEeprom[bar] = false;                           // Van la mau vua hoc
  } else {
    Serial.print(F("INVALID"));
    if (accN < LEARN_MIN_SAMPLES) {
      Serial.print(F(" (qua it mau, can >= "));
      Serial.print(LEARN_MIN_SAMPLES);
      Serial.print(')');
    }
    Serial.println(pattern[bar].valid ? F(" -> GIU mau hop le truoc do") : F(" -> chua co mau cho thanh nay"));
  }
  state = ST_DISARMED;
  Serial.println(F("[LEARN] Trang thai DISARMED. Go A de ARM (cho phep chay khi MATCH)."));
  lastStatusKey = 0xFF;                               // In lai trang thai day du
}

static void updateLearning(unsigned long now) {
  if (now - learnStartMs >= LEARN_MS) {
    finishLearning(now);
    return;
  }
  if (accN >= LEARN_MAX_SAMPLES) return;
  int v[EYES_PER_LINE];
  lineReadBar(learnBar == BAR_FRONT, v);
  if (accN == 0) {
    for (uint8_t i = 0; i < EYES_PER_LINE; i++) accFirst[i] = v[i];
  }
  for (uint8_t i = 0; i < EYES_PER_LINE; i++) {
    long d = (long)v[i] - accFirst[i];
    accSum[i] += d;
    accSumSq[i] += (float)(d * d);
    if (v[i] < accMin[i]) accMin[i] = v[i];
    if (v[i] > accMax[i]) accMax[i] = v[i];
  }
  accN++;
}

// ---------------- So khop ----------------
static void evaluateBar(uint8_t bar) {
  BarMonitor &m = monitor[bar];
  const LinePattern &p = pattern[bar];
  lineReadBar(bar == BAR_FRONT, m.cur);
  float maxErr = 0;
  for (uint8_t i = 0; i < EYES_PER_LINE; i++) {
    float e = fabs(m.cur[i] - p.mean[i]) / p.tol[i];
    m.err[i] = e;
    if (e > maxErr) maxErr = e;
  }
  m.maxErr = maxErr;
  m.haveData = true;
  m.frameMatch = maxErr <= 1.0f;                       // Moi mat deu nam trong dung sai rieng
  if (m.frameMatch) {
    m.miss = 0;
    if (m.hit < 255) m.hit++;
    if (m.hit >= MATCH_CONFIRM_FRAMES) m.matched = true;
  } else {
    m.hit = 0;
    if (m.miss < 255) m.miss++;
    if (m.miss >= MATCH_LOST_FRAMES) m.matched = false;
  }
}

// ---------------- Chay thu tu dong ----------------
static void enterFault(const __FlashStringHelper *reason) {
  motorsOff();
  autoRunning = false;
  state = ST_FAULT;
  Serial.print(F("[AUTO] FAULT: "));
  Serial.print(reason);
  Serial.println(F(" -> da dung, KHOA che do tu chay. Go N de xoa loi."));
}

static void endAutoRun(const __FlashStringHelper *reason, bool fault) {
  motorsOff();
  autoRunning = false;
  waitForLoss = true;                                  // Can mat MATCH (hoac lenh A) moi chay lai
  EncSnap l = encSnapL(), r = encSnapR();
  Serial.print(F("[AUTO] DUNG ("));
  Serial.print(reason);
  Serial.print(F(") sau "));
  Serial.print(millis() - autoStart);
  Serial.print(F(" ms | xung TRAI="));
  Serial.print(l.count - autoStartL.count);
  Serial.print(F(" PHAI="));
  Serial.print(r.count - autoStartR.count);
  Serial.print(F(" | khong hop le="));
  Serial.println((l.invalid - autoStartL.invalid) + (r.invalid - autoStartR.invalid));
  if (fault) enterFault(reason);
}

static void startAutoRun(unsigned long now) {
  if (sideFault(true) || sideFault(false)) {
    enterFault(F("driver: chan dieu khien bi khoa bao ve"));
    return;
  }
  autoStartL = encSnapL();
  autoStartR = encSnapR();
  if (!motorDriveForward(AUTO_RUN_PWM)) {
    enterFault(F("driver tu choi lenh chay"));
    return;
  }
  autoRunning = true;
  waitForLoss = true;
  autoStart = now;
  autoWinT = now;
  autoWinL = autoStartL.count;
  autoWinR = autoStartR.count;
  Serial.print(F("[AUTO] RUN: MATCH"));
  if (monitor[BAR_FRONT].matched) Serial.print(F(" TRUOC"));
  if (monitor[BAR_REAR].matched)  Serial.print(F(" SAU"));
  Serial.print(F(" -> 2 banh tien, PWM "));
  Serial.print(AUTO_RUN_PWM);
  Serial.print(F(", toi da "));
  Serial.print(AUTO_RUN_MAX_MS);
  Serial.println(F(" ms (go S de dung)"));
}

// Kiem tra an toan moi vong loop khi dang chay
static void checkAutoRun(unsigned long now) {
  unsigned long t = now - autoStart;
  if (t >= AUTO_RUN_MAX_MS) {
    endAutoRun(F("het 2 s"), false);
    return;
  }
  if (!motorDriveCheck()) {
    endAutoRun(F("driver: chan IN doc lai sai (chap/qua tai)"), true);
    return;
  }
  if (t < AUTO_ENC_CHECK_MS || now - autoWinT < AUTO_ENC_WINDOW_MS) return;

  EncSnap l = encSnapL(), r = encSnapR();
  long dL = l.count - autoStartL.count, dR = r.count - autoStartR.count;
  long wL = l.count - autoWinL,         wR = r.count - autoWinR;
  unsigned long inv = (l.invalid - autoStartL.invalid) + (r.invalid - autoStartR.invalid);
  autoWinT = now;
  autoWinL = l.count;
  autoWinR = r.count;
  if (dL < AUTO_ENC_MIN_COUNTS || dR < AUTO_ENC_MIN_COUNTS) {
    endAutoRun(F("encoder: tong xung TIEN qua it (banh ket / nguoc chieu / mat xung)"), true);
  } else if (wL < AUTO_ENC_MIN_WINDOW || wR < AUTO_ENC_MIN_WINDOW) {
    endAutoRun(F("encoder: banh ngung quay trong luc chay"), true);
  } else if (inv > AUTO_ENC_MAX_INVALID) {
    endAutoRun(F("encoder: qua nhieu chuyen trang thai loi"), true);
  }
}

// ---------------- Vong cap nhat ----------------
void learnUpdate(unsigned long now, bool otherModeBusy) {
  if (state == ST_LEARNING) {
    updateLearning(now);
    printStatusIfChanged();
    return;
  }
  if (autoRunning) checkAutoRun(now);                  // Thoi gian / driver / encoder: moi vong loop

  if (otherModeBusy || !anyPatternValid()) {           // K/T/L/R/B dang dieu khien dong co: khong theo doi
    if (monitor[BAR_FRONT].hit || monitor[BAR_FRONT].matched) resetMonitor(BAR_FRONT);
    if (monitor[BAR_REAR].hit  || monitor[BAR_REAR].matched)  resetMonitor(BAR_REAR);
    printStatusIfChanged();
    return;
  }

  if (now - lastMonitor >= MATCH_PERIOD_MS) {
    lastMonitor = now;
    for (uint8_t bar = 0; bar < 2; bar++) {
      if (pattern[bar].valid) evaluateBar(bar);        // Chi dung mau da hoc thanh cong
    }
    bool match = combinedMatch();                      // MATCH_TRUOC || MATCH_SAU
    if (!match) waitForLoss = false;
    if (state == ST_ARMED) {
      if (autoRunning && !match) {
        endAutoRun(F("mat mau"), false);
      } else if (!autoRunning && match && !waitForLoss) {
        startAutoRun(now);
      }
    }
  }
  printStatusIfChanged();
}

void learnStop(const __FlashStringHelper *reason) {
  if (state == ST_LEARNING) {
    state = ST_DISARMED;
    Serial.print(barTag(learnBar));
    Serial.print(F("HUY ("));
    Serial.print(reason);
    Serial.println(pattern[learnBar].valid ? F(") -> giu mau cu") : F(") -> chua co mau"));
  }
  if (autoRunning) endAutoRun(reason, false);
  if (state == ST_ARMED) {
    state = ST_DISARMED;
    Serial.print(F(">> DISARMED ("));
    Serial.print(reason);
    Serial.println(')');
  }
}

bool learnIsArmed() { return state == ST_ARMED; }

bool learnReadyToArm() {
  return state != ST_LEARNING && state != ST_FAULT && anyPatternValid();
}

// Goi sau Serial.begin(): nap 2 mau tu EEPROM. KHONG ARM (van DISARMED, dong co dung).
void learnLoadSaved() {
  for (uint8_t bar = 0; bar < 2; bar++) {
    uint8_t r = loadPatternFromEeprom(bar);
    Serial.print(F("[EEPROM] Mau "));
    Serial.print(bar == BAR_FRONT ? F("LINE TRUOC: ") : F("LINE SAU: "));
    if (r == 1) {
      Serial.print(F("DA NAP ("));
      Serial.print(pattern[bar].samples);
      Serial.println(F(" lan doc)"));
    } else if (r == 0) {
      Serial.println(F("chua co mau luu"));
    } else {
      Serial.println(F("du lieu loi/khong hop le -> bo qua (hoc lai bang nut)"));
    }
    resetMonitor(bar);
  }
  if (anyPatternValid()) Serial.println(F("[EEPROM] Trang thai DISARMED - go A de ARM."));
}

// Lenh C: xoa ca 2 mau (RAM + EEPROM). Nguoi goi phai stopAll() truoc.
void learnClearSaved() {
  for (uint8_t bar = 0; bar < 2; bar++) {
    EEPROM.put(eepromAddr(bar), (uint16_t)0xFFFF);   // Xoa magic -> khong con mau hop le
    pattern[bar].valid = false;
    fromEeprom[bar] = false;
    resetMonitor(bar);
  }
  if (state != ST_LEARNING) state = ST_DISARMED;
  lastStatusKey = 0xFF;
  Serial.println(F(">> Da xoa mau LINE TRUOC va LINE SAU (RAM + EEPROM)."));
}

void learnArm() {
  if (state == ST_LEARNING) {
    Serial.println(F(">> Khong ARM duoc: dang hoc mau."));
    return;
  }
  if (state == ST_FAULT) {
    Serial.println(F(">> Khong ARM duoc: dang FAULT. Go N de xoa loi truoc."));
    return;
  }
  if (!anyPatternValid()) {
    // Nut D48/D50 hien dung cho bam line (LineFollow), khong con hoc mau MATCH
    Serial.println(F(">> Khong ARM duoc: chua co mau MATCH hop le. Dong co tiep tuc dung."));
    return;
  }
  if (state == ST_ARMED) {
    if (autoRunning) {
      Serial.println(F(">> Dang chay thu."));
    } else {
      waitForLoss = false;
      Serial.println(F(">> TAI KICH HOAT: se chay neu dang/sap MATCH."));
    }
    return;
  }
  if (sideFault(true) || sideFault(false)) {
    enterFault(F("driver: chan dieu khien bi khoa bao ve"));
    return;
  }
  state = ST_ARMED;
  waitForLoss = combinedMatch();                       // Dang MATCH san -> can MATCH moi hoac A lan nua
  Serial.print(F(">> ARMED: chay 2 banh (PWM "));
  Serial.print(AUTO_RUN_PWM);
  Serial.print(F(", toi da "));
  Serial.print(AUTO_RUN_MAX_MS);
  Serial.println(F(" ms) khi MATCH TRUOC hoac MATCH SAU. S = dung, N = DISARM."));
  if (waitForLoss) Serial.println(F("   Dang MATCH san -> cho mat mau roi MATCH lai, hoac go A lan nua de chay."));
}

void learnDisarm() {
  if (state == ST_LEARNING) {
    Serial.println(F(">> Dang hoc mau - khong doi trang thai."));
    return;
  }
  if (autoRunning) endAutoRun(F("lenh N"), false);
  bool wasFault = state == ST_FAULT;
  state = ST_DISARMED;
  Serial.println(wasFault ? F(">> DISARMED, da xoa FAULT.") : F(">> DISARMED."));
}

void learnPrintStatus() {
  if (!BUTTONS_ENABLED) Serial.println(F("[NUT] Nut CHUA NOI (BUTTONS_ENABLED = false)"));
  for (uint8_t i = 0; BUTTONS_ENABLED && i < NUM_BUTTONS; i++) {
    Serial.print(F("[NUT] D"));
    Serial.print(buttons[i].pin);
    Serial.print(F(" ("));
    Serial.print(BUTTON_NAMES[i]);
    Serial.print(F("): "));
    Serial.print(digitalRead(buttons[i].pin) == HIGH ? F("NHA (HIGH)") : F("DANG NHAN (LOW)"));
    Serial.print(F(" | sau chong doi: "));
    Serial.println(buttons[i].stable ? F("NHA") : F("NHAN"));
  }
  for (uint8_t bar = 0; bar < 2; bar++) {
    Serial.print(bar == BAR_FRONT ? F("[MAU TRUOC] ") : F("[MAU SAU] "));
    if (!pattern[bar].valid) {
      Serial.println(F("chua co mau hop le"));
      continue;
    }
    if (!monitor[bar].haveData) lineReadBar(bar == BAR_FRONT, monitor[bar].cur);
    Serial.print(fromEeprom[bar] ? F("(nap tu EEPROM) ") : F("(vua hoc, da luu EEPROM) "));
    Serial.print(F("hoc tu "));
    Serial.print(pattern[bar].samples);
    Serial.print(F(" mau | dung "));
    Serial.print(monitor[bar].hit);
    Serial.print(F(" / sai "));
    Serial.print(monitor[bar].miss);
    Serial.println(F(" khung lien tiep"));
    for (uint8_t i = 0; i < EYES_PER_LINE; i++) {
      Serial.print(F("   S"));
      Serial.print(i + 1);
      Serial.print(F(": hien tai="));
      Serial.print(monitor[bar].cur[i]);
      Serial.print(F(" mau="));
      Serial.print(pattern[bar].mean[i], 1);
      Serial.print(F(" dung sai="));
      Serial.print(pattern[bar].tol[i], 1);
      Serial.print(F(" sai so chuan hoa="));
      Serial.println(fabs(monitor[bar].cur[i] - pattern[bar].mean[i]) / pattern[bar].tol[i], 2);
    }
  }
  printStatusBlock();
}
