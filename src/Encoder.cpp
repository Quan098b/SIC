#include "Encoder.h"
#include "config.h"

// ============================================================================
// ENCODER - giai ma quadrature bang polling
// ============================================================================
struct Encoder {
  volatile uint8_t *pinRegA;  uint8_t maskA;   // C1
  volatile uint8_t *pinRegB;  uint8_t maskB;   // C2
  volatile uint8_t state;                      // (C1 << 1) | C2
  volatile long count;                         // So dem co dau (+/- theo chieu)
  volatile unsigned long edgesA;               // So lan doi muc kenh C1
  volatile unsigned long edgesB;               // So lan doi muc kenh C2
  volatile unsigned long invalid;              // Chuyen trang thai khong hop le (nhay 2 buoc)
  int8_t sign;                                 // +1 / -1: di toi = count tang
};

static Encoder encL, encR;

// Chi so = (trang thai cu << 2) | trang thai moi; trang thai = (C1 << 1) | C2.
// Thu tu 00 -> 01 -> 11 -> 10 -> 00 = +1. Gia tri 0 o o khac nhau = khong hop le.
static const int8_t QDEC[16] = {
   0, +1, -1,  0,
  -1,  0,  0, +1,
  +1,  0,  0, -1,
   0, -1, +1,  0
};

static inline uint8_t encRead(const Encoder &e) {
  return ((*e.pinRegA & e.maskA) ? 2 : 0) | ((*e.pinRegB & e.maskB) ? 1 : 0);
}

static inline void encPoll(Encoder &e) {
  uint8_t s = encRead(e);
  uint8_t p = e.state;
  if (s == p) return;
  uint8_t diff = s ^ p;
  if (diff & 0x02) e.edgesA++;
  if (diff & 0x01) e.edgesB++;
  int8_t d = QDEC[(p << 2) | s];
  if (d == 0) e.invalid++;
  else        e.count += (e.sign < 0) ? -d : d;
  e.state = s;
}

// ISR duy nhat cua Timer5 trong du an
ISR(TIMER5_COMPA_vect) {
  encPoll(encL);
  encPoll(encR);
}

static void encInit(Encoder &e, uint8_t pinA, uint8_t pinB, int8_t sign) {
  e.sign = sign;
  pinMode(pinA, INPUT_PULLUP);
  pinMode(pinB, INPUT_PULLUP);
  e.pinRegA = portInputRegister(digitalPinToPort(pinA));
  e.maskA   = digitalPinToBitMask(pinA);
  e.pinRegB = portInputRegister(digitalPinToPort(pinB));
  e.maskB   = digitalPinToBitMask(pinB);
  e.state   = encRead(e);
  e.count = 0; e.edgesA = 0; e.edgesB = 0; e.invalid = 0;
}

static void startEncoderSampler() {
  noInterrupts();
  TCCR5A = 0;
  TCCR5B = 0;
  TCNT5  = 0;
  OCR5A  = (F_CPU / 8UL / ENC_SAMPLE_HZ) - 1;   // 16 MHz / 8 / 20 kHz - 1 = 99
  TCCR5B = _BV(WGM52) | _BV(CS51);              // CTC, chia 8
  TIMSK5 = _BV(OCIE5A);
  interrupts();
}

static EncSnap encSnap(const Encoder &e) {
  EncSnap s;
  noInterrupts();
  s.count = e.count; s.edgesA = e.edgesA; s.edgesB = e.edgesB;
  s.invalid = e.invalid; s.state = e.state;
  interrupts();
  return s;
}

static void encZero(Encoder &e) {
  noInterrupts();
  e.count = 0; e.edgesA = 0; e.edgesB = 0; e.invalid = 0;
  interrupts();
}

static void printEncLine(const __FlashStringHelper *name, uint8_t pinA, uint8_t pinB, const EncSnap &s) {
  Serial.print(name);
  Serial.print(F(": count="));
  Serial.print(s.count);
  Serial.print(F(" | muc hien tai C1(D"));
  Serial.print(pinA);
  Serial.print(F(")="));
  Serial.print((s.state >> 1) & 1);
  Serial.print(F(" C2(D"));
  Serial.print(pinB);
  Serial.print(F(")="));
  Serial.print(s.state & 1);
  Serial.print(F(" | so lan doi C1="));
  Serial.print(s.edgesA);
  Serial.print(F(" C2="));
  Serial.print(s.edgesB);
  Serial.print(F(" | khong hop le="));
  Serial.println(s.invalid);
}

// ---------------- Giao dien module ----------------
void encoderInit() {
  encInit(encL, ENC_LEFT_C1, ENC_LEFT_C2, ENC_LEFT_SIGN);
  encInit(encR, ENC_RIGHT_C1, ENC_RIGHT_C2, ENC_RIGHT_SIGN);
  startEncoderSampler();
}

EncSnap encSnapL() { return encSnap(encL); }
EncSnap encSnapR() { return encSnap(encR); }

void encZeroBoth() {
  encZero(encL);
  encZero(encR);
}

void printEncoders() {
  Serial.println(F(">> ENCODER (tu lan Z / khoi dong):"));
  printEncLine(F("   TRAI"), ENC_LEFT_C1, ENC_LEFT_C2, encSnap(encL));
  printEncLine(F("   PHAI"), ENC_RIGHT_C1, ENC_RIGHT_C2, encSnap(encR));
}

// ---------------- Theo doi encoder khi quay banh bang tay ----------------
static bool watching = false;            // Dang theo doi encoder quay tay
static unsigned long watchStart = 0, watchLastPrint = 0, watchLastBeat = 0;
static EncSnap watchBaseL, watchBaseR, watchPrevL, watchPrevR;
static long watchMinL = 0, watchMaxL = 0, watchMinR = 0, watchMaxR = 0;

static void printWatchSide(const __FlashStringHelper *name, const EncSnap &s, const EncSnap &base) {
  Serial.print(name);
  Serial.print(F(" C1="));
  Serial.print((s.state >> 1) & 1);
  Serial.print(F(" C2="));
  Serial.print(s.state & 1);
  Serial.print(F(" count="));
  long c = s.count - base.count;
  if (c > 0) Serial.print('+');
  Serial.print(c);
  Serial.print(F(" (doi C1="));
  Serial.print(s.edgesA - base.edgesA);
  Serial.print(F(" C2="));
  Serial.print(s.edgesB - base.edgesB);
  Serial.print(F(" loi="));
  Serial.print(s.invalid - base.invalid);
  Serial.print(')');
}

void encoderWatchStart() {
  watchBaseL = watchPrevL = encSnap(encL);
  watchBaseR = watchPrevR = encSnap(encR);
  watchMinL = watchMaxL = watchMinR = watchMaxR = 0;
  watching = true;
  watchStart = watchLastPrint = watchLastBeat = millis();
  Serial.println(F(">> THEO DOI ENCODER 30 s - dong co TAT. Hay QUAY BANH BANG TAY:"));
  Serial.println(F("   quay banh TRAI mot chieu roi nguoc lai, sau do lam tuong tu voi banh PHAI."));
  Serial.println(F("   In khi co thay doi (toi da 10 lan/s). Go S de ket thuc som."));
}

static void summarizeWatchSide(const __FlashStringHelper *name, const EncSnap &end, const EncSnap &base,
                               long minC, long maxC, uint8_t pinA, uint8_t pinB) {
  unsigned long dA = end.edgesA - base.edgesA;
  unsigned long dB = end.edgesB - base.edgesB;
  Serial.print(F("   "));
  Serial.print(name);
  Serial.print(F(": doi C1="));
  Serial.print(dA);
  Serial.print(F(" C2="));
  Serial.print(dB);
  Serial.print(F(" | count thap nhat="));
  Serial.print(minC);
  Serial.print(F(" cao nhat="));
  Serial.print(maxC);
  Serial.print(F(" | khong hop le="));
  Serial.println(end.invalid - base.invalid);

  Serial.print(F("     -> "));
  if (dA == 0 && dB == 0) {
    Serial.print(F("KHONG co xung nao. Neu ban DA quay banh nay: kiem tra VCC encoder (3.3-5 V), GND encoder CHUNG GND Mega, day C1->D"));
    Serial.print(pinA);
    Serial.print(F(" C2->D"));
    Serial.println(pinB);
  } else if (dA == 0 || dB == 0) {
    Serial.print(F("CHI kenh "));
    Serial.print(dA ? F("C1") : F("C2"));
    Serial.println(F(" co xung -> kenh con lai hong/ho day, khong xac dinh duoc chieu."));
  } else if (minC < 0 && maxC > 0) {
    Serial.println(F("Co xung ca C1, C2 va count da di ca chieu (+) lan (-) -> encoder nhan duoc chieu quay."));
  } else {
    Serial.println(F("Co xung ca C1, C2 nhung count chi di MOT chieu -> hay quay nguoc lai de kiem tra doi chieu."));
  }
}

static void endWatch(const __FlashStringHelper *reason) {
  watching = false;
  EncSnap l = encSnap(encL);
  EncSnap r = encSnap(encR);
  Serial.print(F(">> KET THUC THEO DOI ENCODER ("));
  Serial.print(reason);
  Serial.println(F("):"));
  summarizeWatchSide(F("TRAI"), l, watchBaseL, watchMinL, watchMaxL, ENC_LEFT_C1, ENC_LEFT_C2);
  summarizeWatchSide(F("PHAI"), r, watchBaseR, watchMinR, watchMaxR, ENC_RIGHT_C1, ENC_RIGHT_C2);
}

void encoderWatchStop(const __FlashStringHelper *reason) {
  if (watching) endWatch(reason);
}

static void updateWatch(unsigned long now) {
  if (now - watchStart >= WATCH_MS) {
    endWatch(F("het 30 s"));
    return;
  }
  if (now - watchLastPrint < WATCH_PRINT_MS) return;

  EncSnap l = encSnap(encL);
  EncSnap r = encSnap(encR);
  long cl = l.count - watchBaseL.count;
  long cr = r.count - watchBaseR.count;
  if (cl < watchMinL) watchMinL = cl;
  if (cl > watchMaxL) watchMaxL = cl;
  if (cr < watchMinR) watchMinR = cr;
  if (cr > watchMaxR) watchMaxR = cr;

  bool changed = l.state != watchPrevL.state || r.state != watchPrevR.state ||
                 l.count != watchPrevL.count || r.count != watchPrevR.count;
  if (!changed && now - watchLastBeat < WATCH_BEAT_MS) return;

  watchLastPrint = now;
  watchLastBeat = now;
  watchPrevL = l;
  watchPrevR = r;
  Serial.print(F("   "));
  Serial.print((now - watchStart) / 1000.0, 1);
  Serial.print(F(" s | "));
  printWatchSide(F("TRAI"), l, watchBaseL);
  Serial.print(F(" | "));
  printWatchSide(F("PHAI"), r, watchBaseR);
  Serial.println();
}

void encoderWatchUpdate(unsigned long now) {
  if (watching) updateWatch(now);
}
