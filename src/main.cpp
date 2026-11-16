#include <Arduino.h>

// ============================================================================
// Kiem tra 2 thanh cam bien do line analog (2 x 8 mat) qua CD74HC4067
// Arduino Mega 2560 - Serial 115200 - in moi 200 ms
//
//  - CHI doc cam bien line. KHONG dieu khien dong co, KHONG PID,
//    KHONG doc encoder trong lan kiem tra nay.
//  - In gia tri ADC tho 0..1023. KHONG gia dinh nguong trang/den.
//
// Lenh Serial (go roi nhan Enter):
//   d : bat/tat bang MIN / MAX / DELTA cua tung mat (de xem mat nao co thay doi)
//   r : xoa MIN / MAX, bat dau do lai
// ============================================================================

// ---------------- CD74HC4067 ----------------
// VCC -> 5V, GND -> GND, EN -> GND (luon bat)
const uint8_t MUX_S0  = 2;
const uint8_t MUX_S1  = 3;
const uint8_t MUX_S2  = 4;
const uint8_t MUX_S3  = 5;
const uint8_t MUX_SIG = A0;

// Thu tu thanh da xac minh bang thu nghiem trang/den thuc te:
//   LINE TRUOC: mat 1..8 -> C8..C15  |  LINE SAU: mat 1..8 -> C0..C7
const uint8_t NUM_CHANNELS   = 16;
const uint8_t EYES_PER_LINE  = 8;
const uint8_t FRONT_BASE_CH  = 8;   // Kenh dau cua LINE TRUOC
const uint8_t REAR_BASE_CH   = 0;   // Kenh dau cua LINE SAU

// ---------------- Encoder (giu nguyen cau hinh, CHUA DUNG o lan kiem tra nay) ----------------
const uint8_t ENC_LEFT_C1  = 28;
const uint8_t ENC_LEFT_C2  = 22;
const uint8_t ENC_RIGHT_C1 = 26;
const uint8_t ENC_RIGHT_C2 = 24;

// ---------------- Thong so doc ----------------
const unsigned long REPORT_MS      = 200;  // Chu ky in ra Serial (dat 3000 khi can che tung mat)
const bool          SHOW_FRONT     = true; // In LINE TRUOC (S1..S8 trai->phai: da kiem tra thuc te)
const bool          SHOW_REAR      = true; // In LINE SAU   (S1..S8 trai->phai: da kiem tra thuc te)
const unsigned int  MUX_SETTLE_US  = 20;  // Cho tin hieu on dinh sau khi doi kenh
const uint8_t       ADC_SAMPLES    = 4;   // So lan doc lay trung binh moi kenh

int  values[NUM_CHANNELS];
int  minValues[NUM_CHANNELS];
int  maxValues[NUM_CHANNELS];
bool showRange = false;

unsigned long lastReport = 0;
char cmdBuf[8];
uint8_t cmdLen = 0;

void selectChannel(uint8_t ch) {
  digitalWrite(MUX_S0, (ch >> 0) & 0x01);
  digitalWrite(MUX_S1, (ch >> 1) & 0x01);
  digitalWrite(MUX_S2, (ch >> 2) & 0x01);
  digitalWrite(MUX_S3, (ch >> 3) & 0x01);
}

int readChannel(uint8_t ch) {
  selectChannel(ch);
  delayMicroseconds(MUX_SETTLE_US);
  analogRead(MUX_SIG);                 // Bo lan doc dau: tu lay mau ADC con giu dien ap kenh cu
  long sum = 0;
  for (uint8_t i = 0; i < ADC_SAMPLES; i++) {
    sum += analogRead(MUX_SIG);
  }
  return (int)(sum / ADC_SAMPLES);
}

void resetRange() {
  for (uint8_t ch = 0; ch < NUM_CHANNELS; ch++) {
    minValues[ch] = 1023;
    maxValues[ch] = 0;
  }
}

void scanAll() {
  for (uint8_t ch = 0; ch < NUM_CHANNELS; ch++) {
    int v = readChannel(ch);
    values[ch] = v;
    if (v < minValues[ch]) minValues[ch] = v;
    if (v > maxValues[ch]) maxValues[ch] = v;
  }
}

// In so canh phai 4 ky tu de cac cot thang hang
void printPadded(int v) {
  if (v < 1000) Serial.print(' ');
  if (v < 100)  Serial.print(' ');
  if (v < 10)   Serial.print(' ');
  Serial.print(v);
}

// In 8 gia tri cua 1 thanh thanh 2 dong, moi dong 4 mat
void printEightRow(const int *arr, uint8_t firstChannel) {
  for (uint8_t i = 0; i < EYES_PER_LINE; i++) {
    Serial.print('S');
    Serial.print(i + 1);
    Serial.print(F(": "));
    printPadded(arr[firstChannel + i]);
    if (i == 3 || i == 7) Serial.println();
    else Serial.print(F(" | "));
  }
}

void printReport() {
  Serial.println(F("========== LINE SENSOR =========="));
  if (SHOW_FRONT) {
    Serial.println(F("LINE TRUOC (C8-C15):"));
    printEightRow(values, FRONT_BASE_CH);
  }
  if (SHOW_FRONT && SHOW_REAR) Serial.println();
  if (SHOW_REAR) {
    Serial.println(F("LINE SAU (C0-C7):"));
    printEightRow(values, REAR_BASE_CH);
  }

  if (showRange) {
    int delta[NUM_CHANNELS];
    for (uint8_t ch = 0; ch < NUM_CHANNELS; ch++) delta[ch] = maxValues[ch] - minValues[ch];
    Serial.println(F("---- MIN / MAX / DELTA (tu lan reset 'r') ----"));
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

void handleCommand(const char *cmd) {
  if (strcmp(cmd, "d") == 0) {
    showRange = !showRange;
    Serial.println(showRange ? F(">> Bat bang MIN/MAX/DELTA") : F(">> Tat bang MIN/MAX/DELTA"));
  } else if (strcmp(cmd, "r") == 0) {
    resetRange();
    Serial.println(F(">> Da xoa MIN/MAX"));
  } else {
    Serial.println(F(">> Lenh khong hop le. Dung: d (bat/tat MIN/MAX/DELTA), r (xoa MIN/MAX)"));
  }
}

void readCommands() {
  while (Serial.available()) {
    char ch = (char)Serial.read();
    if (ch == '\r' || ch == '\n') {
      if (cmdLen > 0) {
        cmdBuf[cmdLen] = '\0';
        handleCommand(cmdBuf);
        cmdLen = 0;
      }
    } else if (cmdLen < sizeof(cmdBuf) - 1) {
      cmdBuf[cmdLen++] = (char)tolower(ch);
    }
  }
}

void setup() {
  pinMode(MUX_S0, OUTPUT);
  pinMode(MUX_S1, OUTPUT);
  pinMode(MUX_S2, OUTPUT);
  pinMode(MUX_S3, OUTPUT);
  pinMode(MUX_SIG, INPUT);
  selectChannel(0);

  Serial.begin(115200);
  resetRange();

  Serial.println(F("=== KIEM TRA CAM BIEN LINE QUA CD74HC4067 ==="));
  Serial.println(F("S0=D2 S1=D3 S2=D4 S3=D5 SIG=A0 | TRUOC=C8..C15 SAU=C0..C7"));
  Serial.println(F("Gia tri ADC tho 0..1023, chua hieu chuan trang/den."));
  Serial.println(F("Lenh: d = bat/tat MIN/MAX/DELTA, r = xoa MIN/MAX"));
}

void loop() {
  readCommands();
  scanAll();

  unsigned long now = millis();
  if (now - lastReport >= REPORT_MS) {
    lastReport = now;
    printReport();
  }
}
