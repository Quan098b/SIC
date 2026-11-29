#include "Sonar.h"
#include "config.h"

// ============================================================================
// 4 CAM BIEN SIEU AM
// ============================================================================
static int16_t lastMm[SONAR_COUNT] = {-1, -1, -1, -1};
static uint8_t nearCnt[SONAR_COUNT] = {0, 0, 0, 0};
static uint8_t clearCnt[SONAR_COUNT] = {0, 0, 0, 0};
static unsigned long lastPingMs = 0;
static uint8_t nextIdx = 0;
static int stopMm = SONAR_STOP_MM, clearMm = SONAR_CLEAR_MM;   // Nguong dang dung (sonarSetStop)

const __FlashStringHelper *sonarName(uint8_t i) {
  switch (i) {
    case 0: return F("1 truoc PHAI");
    case 1: return F("2 truoc TRAI");
    case 2: return F("3 sau TRAI");
    default: return F("4 sau PHAI");
  }
}

void sonarInit() {
  for (uint8_t i = 0; i < SONAR_COUNT; i++) {
    pinMode(SONAR_TRIG[i], OUTPUT);
    digitalWrite(SONAR_TRIG[i], LOW);
    pinMode(SONAR_ECHO[i], INPUT);
  }
}

// Do 1 cam bien. Tra ve mm, -1 = vat xa hon SONAR_MAX_US, -2 = echo con HIGH (bo qua), -3 = KHONG co xung echo
static int measureMm(uint8_t i) {
  uint8_t trig = SONAR_TRIG[i], echo = SONAR_ECHO[i];
  if (digitalRead(echo) == HIGH) return -2;          // Echo cua lan truoc chua ket thuc -> lan sau
  digitalWrite(trig, LOW);
  delayMicroseconds(2);
  digitalWrite(trig, HIGH);
  delayMicroseconds(10);
  digitalWrite(trig, LOW);
  unsigned long t0 = micros();
  while (digitalRead(echo) == LOW) {
    if (micros() - t0 > 3000) return -3;              // Khong co xung echo -> cam bien khong tra loi
  }
  unsigned long ts = micros();
  while (digitalRead(echo) == HIGH) {
    if (micros() - ts > SONAR_MAX_US) return -1;      // Vat xa hon tam can quan tam
  }
  unsigned long w = micros() - ts;
  return (int)(w * 343UL / 2000UL);                   // mm = us x 0.343 / 2
}

static void accept(uint8_t i, int mm) {
  if (mm == -2) return;
  if (mm == -3) mm = -1;                              // Khong tra loi -> coi nhu khong co vat
  lastMm[i] = mm;
  if (mm >= SONAR_MIN_MM && mm < stopMm) { if (nearCnt[i] < 255) nearCnt[i]++; }
  else nearCnt[i] = 0;
  if (mm < 0 || mm >= clearMm) { if (clearCnt[i] < 255) clearCnt[i]++; }   // Khong co vat / xa
  else if (mm >= SONAR_MIN_MM) clearCnt[i] = 0;                                      // Con vat gan
  // (mm < SONAR_MIN_MM: so do khong hop le -> giu nguyen bo dem)
}

void sonarUpdate(unsigned long now, uint8_t mask) {
  if (!SONAR_ENABLED || mask == 0 || now - lastPingMs < SONAR_GAP_MS) return;
  for (uint8_t k = 0; k < SONAR_COUNT; k++) {         // Cam bien tiep theo trong mask
    uint8_t i = (nextIdx + k) % SONAR_COUNT;
    if (mask & (1 << i)) {
      lastPingMs = now;
      accept(i, measureMm(i));
      nextIdx = (i + 1) % SONAR_COUNT;
      return;
    }
  }
}

int sonarMm(uint8_t i) { return i < SONAR_COUNT ? lastMm[i] : -1; }

int8_t sonarNear(uint8_t mask) {
  if (!SONAR_ENABLED) return -1;
  for (uint8_t i = 0; i < SONAR_COUNT; i++) {
    if ((mask & (1 << i)) && nearCnt[i] >= SONAR_CONFIRM) return (int8_t)i;
  }
  return -1;
}

bool sonarClear(uint8_t mask) {
  for (uint8_t i = 0; i < SONAR_COUNT; i++) {
    if ((mask & (1 << i)) && clearCnt[i] < SONAR_CLEAR_CONFIRM) return false;
  }
  return true;
}

void sonarReset() {
  for (uint8_t i = 0; i < SONAR_COUNT; i++) { nearCnt[i] = 0; clearCnt[i] = 0; }
}

void sonarSetStop(int s, int c) {
  if (s == stopMm && c == clearMm) return;
  stopMm = s;
  clearMm = c;
  sonarReset();
}

void sonarPrint() {
  Serial.print(F("[SA] Sieu am (dung khi < "));
  Serial.print(SONAR_STOP_MM / 10);
  Serial.println(F(" cm):"));
  for (uint8_t i = 0; i < SONAR_COUNT; i++) {
    int mm = -2;
    for (uint8_t t = 0; t < 3 && mm == -2; t++) { mm = measureMm(i); if (mm == -2) delay(30); }
    delay(30);                                        // Cho tieng vang tat truoc cam bien sau
    Serial.print(F("  "));
    Serial.print(sonarName(i));
    Serial.print(F(" (trig D"));
    Serial.print(SONAR_TRIG[i]);
    Serial.print(F(" echo D"));
    Serial.print(SONAR_ECHO[i]);
    Serial.print(F("): "));
    if (mm >= 0) {
      Serial.print(mm / 10.0f, 1);
      Serial.println(mm < SONAR_MIN_MM ? F(" cm  <- KHONG HOP LE (< 2 cm): kiem tra nguon 5V / GND / day echo") : F(" cm"));
    }
    else if (mm == -2) Serial.println(F("echo dang HIGH (bo qua)"));
    else if (mm == -3) Serial.println(F("KHONG TRA LOI (khong co xung echo): kiem tra nguon / day Trig, Echo"));
    else { Serial.print(F("xa hon ")); Serial.print(SONAR_MAX_US * 343UL / 20000UL); Serial.println(F(" cm (khong co vat gan)")); }
  }
}
