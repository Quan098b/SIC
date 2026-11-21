#include "LineSensor.h"
#include "config.h"

// ============================================================================
// CAM BIEN LINE - 2 thanh x 8 mat noi TRUC TIEP (khong qua mux)
//   Thanh TRUOC: S1..S8 = A0..A7  |   Thanh SAU: S1..S8 = A8..A15
// Mang noi bo 16 phan tu: 0..7 = TRUOC, 8..15 = SAU.
// ============================================================================
const uint8_t NUM_EYES = 2 * EYES_PER_LINE;
static int  values[NUM_EYES];
static int  minValues[NUM_EYES];
static int  maxValues[NUM_EYES];
static bool showRange = false;
static bool linePrint = false;   // Tat mac dinh de khong lan voi ket qua test dong co; bat bang lenh P
static unsigned long lastReport = 0;

static uint8_t eyePin(uint8_t idx) {
  return idx < EYES_PER_LINE ? LINE_PINS[idx] : REAR_LINE_PINS[idx - EYES_PER_LINE];
}

static int readPin(uint8_t pin) {
  analogRead(pin);                     // Bo lan doc dau: tu lay mau ADC con giu dien ap chan truoc
  long sum = 0;
  for (uint8_t k = 0; k < ADC_SAMPLES; k++) {
    sum += analogRead(pin);
  }
  return (int)(sum / ADC_SAMPLES);
}

static void resetRange() {
  for (uint8_t i = 0; i < NUM_EYES; i++) {
    minValues[i] = 1023;
    maxValues[i] = 0;
  }
}

static void scanAll() {
  for (uint8_t i = 0; i < NUM_EYES; i++) {
    if (i >= EYES_PER_LINE && !REAR_LINE_ENABLED) { values[i] = 0; continue; }
    int v = readPin(eyePin(i));
    values[i] = v;
    if (v < minValues[i]) minValues[i] = v;
    if (v > maxValues[i]) maxValues[i] = v;
  }
}

// In so canh phai 4 ky tu de cac cot thang hang
static void printPadded(int v) {
  if (v < 1000) Serial.print(' ');
  if (v < 100)  Serial.print(' ');
  if (v < 10)   Serial.print(' ');
  Serial.print(v);
}

// In 8 gia tri cua 1 thanh thanh 2 dong, moi dong 4 mat
static void printEightRow(const int *arr, uint8_t first) {
  for (uint8_t i = 0; i < EYES_PER_LINE; i++) {
    Serial.print('S');
    Serial.print(i + 1);
    Serial.print(F(": "));
    printPadded(arr[first + i]);
    if (i == 3 || i == 7) Serial.println();
    else Serial.print(F(" | "));
  }
}

static void printReport() {
  Serial.println(F("========== LINE SENSOR =========="));
  Serial.println(F("LINE TRUOC (S1..S8 = A0..A7):"));
  printEightRow(values, 0);
  if (REAR_LINE_ENABLED) {
    Serial.println(F("LINE SAU (S1..S8 = A8..A15):"));
    printEightRow(values, EYES_PER_LINE);
  }
  if (showRange) {
    int delta[NUM_EYES];
    for (uint8_t i = 0; i < NUM_EYES; i++) delta[i] = maxValues[i] - minValues[i];
    Serial.println(F("---- MIN / MAX / DELTA (tu lan xoa 'X') ----"));
    for (uint8_t bar = 0; bar < (REAR_LINE_ENABLED ? 2 : 1); bar++) {
      const __FlashStringHelper *name = bar == 0 ? F("LINE TRUOC") : F("LINE SAU");
      uint8_t first = bar * EYES_PER_LINE;
      Serial.print(name); Serial.println(F(" MIN:"));
      printEightRow(minValues, first);
      Serial.print(name); Serial.println(F(" MAX:"));
      printEightRow(maxValues, first);
      Serial.print(name); Serial.println(F(" DELTA:"));
      printEightRow(delta, first);
    }
  }
  Serial.println(F("================================="));
}

// ---------------- Giao dien module ----------------
void lineInit() {
  for (uint8_t i = 0; i < (REAR_LINE_ENABLED ? NUM_EYES : EYES_PER_LINE); i++) pinMode(eyePin(i), INPUT);
  resetRange();
}

void lineUpdate(unsigned long now) {
  if (linePrint) {
    scanAll();
    if (now - lastReport >= REPORT_MS) {
      lastReport = now;
      printReport();
    }
  }
}

bool lineTogglePrint() {
  linePrint = !linePrint;
  return linePrint;
}

bool lineToggleRange() {
  showRange = !showRange;
  return showRange;
}

void lineResetRange() {
  resetRange();
}

bool linePrintEnabled() {
  return linePrint;
}

void lineReadBar(bool front, int out[]) {
  const uint8_t *pins = front ? LINE_PINS : REAR_LINE_PINS;
  for (uint8_t i = 0; i < EYES_PER_LINE; i++) {
    out[i] = (front || REAR_LINE_ENABLED) ? readPin(pins[i]) : 0;   // Thanh SAU tat -> 0
  }
}
