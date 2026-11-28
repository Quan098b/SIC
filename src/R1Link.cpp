#include "R1Link.h"
#include "config.h"

// ============================================================================
// TIN TU R1 (3 chan tu ESP32-S3 tren R2)
// ============================================================================
static const uint8_t PINS[3] = {R1_PIN_VALID, R1_PIN_HOLD, R1_PIN_PLACED};
static uint8_t stable[3] = {1, 1, 1};     // Muc da loc (mac dinh 1 = khong kich / mat song)
static uint8_t last[3]   = {1, 1, 1};
static uint8_t cnt[3]    = {0, 0, 0};
static unsigned long lastReadMs = 0;
static uint16_t placeEvents = 0;          // So lan GPIO6 doi muc (khi co tin) - de xem bang lenh Y

void r1Init() {
  for (uint8_t i = 0; i < 3; i++) {
    pinMode(PINS[i], INPUT);              // KHONG INPUT_PULLUP (keo len 5 V hai chan ESP32 3.3 V)
    uint8_t v = digitalRead(PINS[i]);
    stable[i] = last[i] = v;
  }
}

void r1Update(unsigned long now) {
  if (now - lastReadMs < R1_READ_MS) return;
  lastReadMs = now;
  uint8_t prevPlaced = stable[2];
  for (uint8_t i = 0; i < 3; i++) {
    uint8_t v = digitalRead(PINS[i]);
    if (v == last[i]) { if (cnt[i] < 255) cnt[i]++; }
    else { last[i] = v; cnt[i] = 0; }
    if (cnt[i] >= R1_DEBOUNCE && stable[i] != v) stable[i] = v;
  }
  if (stable[0] == 0 && stable[2] != prevPlaced) {
    placeEvents++;
    Serial.print(F("[R1] DAT XONG WIP (GPIO6 doi muc, lan "));
    Serial.print(placeEvents);
    Serial.println(')');
  }
}

bool r1Valid()        { return stable[0] == 0; }
bool r1Holding()      { return stable[1] == 0; }
uint8_t r1PlacedLevel() { return stable[2]; }

void r1Print() {
  Serial.print(F("[R1] Tin R1 (D"));
  Serial.print(R1_PIN_VALID);
  Serial.print(F("/D"));
  Serial.print(R1_PIN_HOLD);
  Serial.print(F("/D"));
  Serial.print(R1_PIN_PLACED);
  Serial.print(F(" = GPIO4/5/6): muc "));
  Serial.print(stable[0]);
  Serial.print('/');
  Serial.print(stable[1]);
  Serial.print('/');
  Serial.print(stable[2]);
  Serial.print(F(" | "));
  if (!r1Valid()) {
    Serial.println(F("MAT SONG (GPIO4 = 1) -> bo qua cam / dat"));
    return;
  }
  Serial.print(F("CO TIN | R1 cam WIP: "));
  Serial.print(r1Holding() ? F("CO") : F("khong"));
  Serial.print(F(" | so lan dat thay duoc: "));
  Serial.println(placeEvents);
}
