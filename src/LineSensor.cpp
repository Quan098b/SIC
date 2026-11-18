#include "LineSensor.h"
#include "config.h"

// ============================================================================
// CAM BIEN LINE (giu nguyen chuc nang cu)
// ============================================================================
static int  values[NUM_CHANNELS];
static int  minValues[NUM_CHANNELS];
static int  maxValues[NUM_CHANNELS];
static bool showRange = false;
static bool linePrint = false;   // Tat mac dinh de khong lan voi ket qua test dong co; bat bang lenh P
static unsigned long lastReport = 0;

static void selectChannel(uint8_t ch) {
  digitalWrite(MUX_S0, (ch >> 0) & 0x01);
  digitalWrite(MUX_S1, (ch >> 1) & 0x01);
  digitalWrite(MUX_S2, (ch >> 2) & 0x01);
  digitalWrite(MUX_S3, (ch >> 3) & 0x01);
}

static int readChannel(uint8_t ch) {
  selectChannel(ch);
  delayMicroseconds(MUX_SETTLE_US);
  analogRead(MUX_SIG);                 // Bo lan doc dau: tu lay mau ADC con giu dien ap kenh cu
  long sum = 0;
  for (uint8_t i = 0; i < ADC_SAMPLES; i++) {
    sum += analogRead(MUX_SIG);
  }
  return (int)(sum / ADC_SAMPLES);
}

static void resetRange() {
  for (uint8_t ch = 0; ch < NUM_CHANNELS; ch++) {
    minValues[ch] = 1023;
    maxValues[ch] = 0;
  }
}

static bool channelShown(uint8_t ch) {
  bool front = (uint8_t)(ch - FRONT_BASE_CH) < EYES_PER_LINE;   // Dung ca khi FRONT_BASE_CH = 0
  return front ? SHOW_FRONT : SHOW_REAR;
}

static void scanAll() {
  for (uint8_t ch = 0; ch < NUM_CHANNELS; ch++) {
    if (!channelShown(ch)) continue;              // Thanh tat (vd LINE SAU) -> khong quet
    int v = readChannel(ch);
    values[ch] = v;
    if (v < minValues[ch]) minValues[ch] = v;
    if (v > maxValues[ch]) maxValues[ch] = v;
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
static void printEightRow(const int *arr, uint8_t firstChannel) {
  for (uint8_t i = 0; i < EYES_PER_LINE; i++) {
    Serial.print('S');
    Serial.print(i + 1);
    Serial.print(F(": "));
    printPadded(arr[firstChannel + i]);
    if (i == 3 || i == 7) Serial.println();
    else Serial.print(F(" | "));
  }
}

static void printReport() {
  Serial.println(F("========== LINE SENSOR =========="));
  if (SHOW_FRONT) {
    Serial.print(F("LINE TRUOC (C"));
    Serial.print(FRONT_BASE_CH);
    Serial.print(F("-C"));
    Serial.print(FRONT_BASE_CH + EYES_PER_LINE - 1);
    Serial.println(F("):"));
    printEightRow(values, FRONT_BASE_CH);
  }
  if (SHOW_FRONT && SHOW_REAR) Serial.println();
  if (SHOW_REAR) {
    Serial.print(F("LINE SAU (C"));
    Serial.print(REAR_BASE_CH);
    Serial.print(F("-C"));
    Serial.print(REAR_BASE_CH + EYES_PER_LINE - 1);
    Serial.println(F("):"));
    printEightRow(values, REAR_BASE_CH);
  }

  if (showRange) {
    int delta[NUM_CHANNELS];
    for (uint8_t ch = 0; ch < NUM_CHANNELS; ch++) delta[ch] = maxValues[ch] - minValues[ch];
    Serial.println(F("---- MIN / MAX / DELTA (tu lan xoa 'X') ----"));
    const uint8_t bases[2] = {FRONT_BASE_CH, REAR_BASE_CH};
    for (uint8_t line = 0; line < 2; line++) {
      if ((line == 0 && !SHOW_FRONT) || (line == 1 && !SHOW_REAR)) continue;
      uint8_t base = bases[line];
      const __FlashStringHelper *name = (line == 0) ? F("LINE TRUOC") : F("LINE SAU");
      Serial.print(name);
      Serial.println(F(" MIN:"));
      printEightRow(minValues, base);
      Serial.print(name);
      Serial.println(F(" MAX:"));
      printEightRow(maxValues, base);
      Serial.print(name);
      Serial.println(F(" DELTA:"));
      printEightRow(delta, base);
    }
  }
  Serial.println(F("================================="));
}

// ---------------- Giao dien module ----------------
void lineInit() {
  pinMode(MUX_S0, OUTPUT);
  pinMode(MUX_S1, OUTPUT);
  pinMode(MUX_S2, OUTPUT);
  pinMode(MUX_S3, OUTPUT);
  pinMode(MUX_SIG, INPUT);
  selectChannel(0);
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
  uint8_t base = front ? FRONT_BASE_CH : REAR_BASE_CH;
  for (uint8_t i = 0; i < EYES_PER_LINE; i++) {
    out[i] = readChannel(base + i);
  }
}
