#include "Motor.h"
#include "config.h"
#include "Encoder.h"

// ============================================================================
// DONG CO
// ============================================================================
static RunMode runMode = RUN_NONE;
static unsigned long runStart = 0;
static unsigned long lastRunPrint = 0;
static uint8_t pwmTest = PWM_START;
static EncSnap runStartL, runStartR;

// Chan doan
static const uint8_t NUM_DIAG_PINS = 6;
static const uint8_t DIAG_PINS[NUM_DIAG_PINS] = {
  DRV_ENA1, DRV_IN1, DRV_IN2, DRV_ENA2, DRV_IN3, DRV_IN4
};
// Chan dieu khien bi loi (ghi LOW ma doc HIGH luc khoi dong) -> chuyen INPUT de bao ve, khong dung
// Chi so trung voi DIAG_PINS[0..5]: 0=ENA1 1=IN1 2=IN2 3=ENA2 4=IN3 5=IN4
static bool drvFault[6] = {false, false, false, false, false, false};
static int8_t diagIdx = -1;              // Chan dang duoc giu HIGH (-1 = khong)
static unsigned long diagStart = 0;
static bool autoDrive = false;           // Dang chay tien theo motorDriveForward()

static const __FlashStringHelper *diagName(uint8_t i) {
  switch (i) {
    case 0:  return F("ENA1");
    case 1:  return F("IN1 ");
    case 2:  return F("IN2 ");
    case 3:  return F("ENA2");
    case 4:  return F("IN3 ");
    default: return F("IN4 ");
  }
}

void motorsOff() {
  // digitalWrite LOW cung tat PWM. Bo qua chan da bi chuyen INPUT de bao ve.
  for (uint8_t i = 0; i < 6; i++) {
    if (!drvFault[i]) digitalWrite(DIAG_PINS[i], LOW);
  }
  autoDrive = false;
}

void motorInit() {
  for (uint8_t i = 0; i < 6; i++) {
    digitalWrite(DIAG_PINS[i], LOW);   // Ghi LOW truoc khi chuyen OUTPUT -> khong co xung HIGH
    pinMode(DIAG_PINS[i], OUTPUT);
  }
  // Kiem tra doc lai: chan dang xuat LOW ma doc HIGH = bi keo len tu ben ngoai (chap 5V,
  // jumper ENA tren driver, hoac tang xuat cua chan hong) -> chuyen INPUT de khong dot chan.
  delayMicroseconds(50);
  for (uint8_t i = 0; i < 6; i++) {
    if (digitalRead(DIAG_PINS[i]) == HIGH) {
      pinMode(DIAG_PINS[i], INPUT);
      drvFault[i] = true;
    }
  }
  // Chan khong dung de INPUT mac dinh sau reset (D2..D10 de danh cho PWM dong co sau nay) - xem config.h
}

bool sideFault(bool left) {
  // DIAG_PINS[0..2] = kenh A, [3..5] = kenh B
  bool channelB = left ? LEFT_ON_CHANNEL_B : !LEFT_ON_CHANNEL_B;
  uint8_t b = channelB ? 3 : 0;
  return drvFault[b] || drvFault[b + 1] || drvFault[b + 2];
}

void printDriverFaults() {
  for (uint8_t i = 0; i < 6; i++) {
    if (!drvFault[i]) continue;
    Serial.print(F("[BAO VE] "));
    Serial.print(diagName(i));
    Serial.print(F(" (D"));
    Serial.print(DIAG_PINS[i]);
    Serial.println(F("): ghi LOW nhung doc lai HIGH -> chan bi keo len tu ben ngoai."));
    Serial.println(F("         Nghi: jumper/day ENA->5V tren XY-160D, chap 5V, hoac chan Mega hong."));
    Serial.print(F("         Da chuyen chan sang INPUT. Dong co "));
    Serial.print(((i >= 3) == LEFT_ON_CHANNEL_B) ? F("TRAI") : F("PHAI"));
    Serial.println(F(" bi KHOA cho den khi sua va reset."));
  }
}

static bool runsLeft(RunMode m)  { return m == RUN_LEFT  || m == RUN_BOTH; }
static bool runsRight(RunMode m) { return m == RUN_RIGHT || m == RUN_BOTH; }

// In trang thai 1 chan: che do, muc ghi (PORT), muc doc lai thuc te tren chan (PIN)
static void printPinState(uint8_t i) {
  uint8_t pin  = DIAG_PINS[i];
  uint8_t port = digitalPinToPort(pin);
  uint8_t mask = digitalPinToBitMask(pin);
  bool isOut = (*portModeRegister(port) & mask) != 0;
  bool wr    = (*portOutputRegister(port) & mask) != 0;
  bool rd    = (*portInputRegister(port) & mask) != 0;
  bool pwmOn = (pin == MOTOR_L_EN && runsLeft(runMode)) || (pin == MOTOR_R_EN && runsRight(runMode)) ||
               (autoDrive && (pin == MOTOR_L_EN || pin == MOTOR_R_EN));

  Serial.print(F("  "));
  Serial.print(diagName(i));
  Serial.print(F(" = D"));
  Serial.print(pin);
  if (pin < 10) Serial.print(' ');
  if (i < 6 && drvFault[i]) Serial.print(F(" | BAO VE "));
  else Serial.print(isOut ? F(" | OUTPUT") : F(" | INPUT "));
  Serial.print(F(" | ghi="));
  if (pwmOn)      Serial.print(F("PWM "));
  else if (isOut) Serial.print(wr ? F("HIGH") : F("LOW "));
  else            Serial.print(F("-   "));
  Serial.print(F(" | doc lai="));
  Serial.print(rd ? F("HIGH") : F("LOW "));
  if (isOut && !pwmOn && wr != rd) Serial.print(F("  [LOI] ghi != doc -> chan bi chap GND/5V hoac qua tai"));
  Serial.println();
}

void printGpioTable() {
  Serial.println(F(">> TRANG THAI GPIO XY-160D (ghi = Arduino xuat, doc lai = muc that tren chan Mega):"));
  for (uint8_t i = 0; i < NUM_DIAG_PINS; i++) printPinState(i);
  Serial.print(F("  PWM cho lan chay sau = "));
  Serial.print(pwmTest);
  Serial.println(F("/255"));
}

// Kiem tra encoder sau 1 lan chay
static void checkRunEncoder(const __FlashStringHelper *name, bool driven,
                            const EncSnap &a, const EncSnap &b, uint8_t pinA, uint8_t pinB) {
  long dCount = b.count - a.count;
  unsigned long dA = b.edgesA - a.edgesA;
  unsigned long dB = b.edgesB - a.edgesB;
  unsigned long dInv = b.invalid - a.invalid;

  Serial.print(F("   "));
  Serial.print(name);
  Serial.print(driven ? F(" (CO PWM)   ") : F(" (KHONG PWM)"));
  Serial.print(F(": delta count="));
  if (dCount > 0) Serial.print('+');
  Serial.print(dCount);
  Serial.print(F(" | doi muc C1="));
  Serial.print(dA);
  Serial.print(F(" C2="));
  Serial.print(dB);
  Serial.print(F(" | khong hop le="));
  Serial.println(dInv);

  if (driven) {
    if (dA == 0 && dB == 0) {
      Serial.print(F("   [CHUA RO] Encoder "));
      Serial.print(name);
      Serial.println(F(" khong co xung. CHUA du ket luan loi encoder:"));
      Serial.println(F("         neu banh KHONG quay -> kiem tra driver/nguon truoc (lenh G, 1..6);"));
      Serial.print(F("         neu banh CO quay -> kiem tra nguon encoder, GND chung, day C1->D"));
      Serial.print(pinA);
      Serial.print(F(", C2->D"));
      Serial.print(pinB);
      Serial.println(F(" (lenh W)."));
    } else if (dA == 0 || dB == 0) {
      Serial.print(F("   [LOI] Encoder "));
      Serial.print(name);
      Serial.print(F(": chi kenh "));
      Serial.print(dA ? F("C1") : F("C2"));
      Serial.print(F(" co xung, kenh "));
      Serial.print(dA ? F("C2 (D") : F("C1 (D"));
      Serial.print(dA ? pinB : pinA);
      Serial.println(F(") KHONG co -> khong xac dinh duoc chieu. Kiem tra day kenh do."));
    }
  } else if (dA > 0 || dB > 0) {
    Serial.print(F("   [CANH BAO] Encoder "));
    Serial.print(name);
    Serial.println(F(" co xung du dong co nay KHONG duoc chay -> co the dao day dong co/encoder trai-phai, hoac banh bi xoay."));
  }
  if (dInv > 0) {
    Serial.print(F("   [CANH BAO] "));
    Serial.print(dInv);
    Serial.println(F(" chuyen trang thai khong hop le -> nhieu tin hieu hoac xung qua nhanh so voi tan so lay mau."));
  }
}

void motorEndPinTest(const __FlashStringHelper *reason) {
  if (diagIdx < 0) return;
  uint8_t pin = DIAG_PINS[diagIdx];
  digitalWrite(pin, LOW);
  Serial.print(F(">> Ket thuc thu chan "));
  Serial.print(diagName(diagIdx));
  Serial.print(F(" ("));
  Serial.print(reason);
  Serial.println(F(") -> LOW"));
  diagIdx = -1;
}

// Phan cuoi cua stopAll(): bao cao lan chay L/R/B (neu co)
void motorFinishRun(const __FlashStringHelper *reason, bool quiet) {
  if (runMode == RUN_NONE) {
    if (!quiet) {
      Serial.print(F(">> DUNG ("));
      Serial.print(reason);
      Serial.println(F("). Moi chan dieu khien dong co = LOW."));
    }
    return;
  }
  RunMode m = runMode;
  runMode = RUN_NONE;
  unsigned long ran = millis() - runStart;
  EncSnap endL = encSnapL();
  EncSnap endR = encSnapR();

  Serial.print(F(">> DUNG ("));
  Serial.print(reason);
  Serial.print(F("). Da chay "));
  Serial.print(ran);
  Serial.println(F(" ms."));
  checkRunEncoder(F("TRAI"), runsLeft(m),  runStartL, endL, ENC_LEFT_C1,  ENC_LEFT_C2);
  checkRunEncoder(F("PHAI"), runsRight(m), runStartR, endR, ENC_RIGHT_C1, ENC_RIGHT_C2);
}

// Dat chieu TIEN co dinh (theo MOTOR_x_REVERSE) cho dong co duoc chon. Khong dao chieu khi dang chay.
void setDirections(bool left, bool right) {
  if (left) {
    digitalWrite(MOTOR_L_INA, MOTOR_L_REVERSE ? LOW : HIGH);
    digitalWrite(MOTOR_L_INB, MOTOR_L_REVERSE ? HIGH : LOW);
  }
  if (right) {
    digitalWrite(MOTOR_R_INA, MOTOR_R_REVERSE ? LOW : HIGH);
    digitalWrite(MOTOR_R_INB, MOTOR_R_REVERSE ? HIGH : LOW);
  }
}

void motorStartRun(RunMode m) {
  if ((runsLeft(m) && sideFault(true)) || (runsRight(m) && sideFault(false))) {
    Serial.println(F(">> TU CHOI CHAY: chan dieu khien cua dong co nay dang bi khoa bao ve."));
    printDriverFaults();
    return;
  }

  runStartL = encSnapL();
  runStartR = encSnapR();

  setDirections(runsLeft(m), runsRight(m));
  if (runsLeft(m))  analogWrite(MOTOR_L_EN, pwmTest);
  if (runsRight(m)) analogWrite(MOTOR_R_EN, pwmTest);
  runMode = m;
  runStart = millis();
  lastRunPrint = runStart;

  Serial.print(F(">> CHAY "));
  Serial.print(m == RUN_LEFT ? F("TRAI") : (m == RUN_RIGHT ? F("PHAI") : F("CA HAI")));
  Serial.print(F(" | PWM="));
  Serial.print(pwmTest);
  Serial.println(F("/255 | toi da 2 s (go S de dung ngay)"));
}

static void printRunProgress() {
  EncSnap l = encSnapL();
  EncSnap r = encSnapR();
  Serial.print(F("   t="));
  Serial.print(millis() - runStart);
  Serial.print(F(" ms | TRAI delta="));
  Serial.print(l.count - runStartL.count);
  Serial.print(F(" | PHAI delta="));
  Serial.println(r.count - runStartR.count);
}

bool motorRunActive() {
  return runMode != RUN_NONE;
}

bool motorRunExpired(unsigned long now) {
  return now - runStart >= RUN_LIMIT_MS;
}

void motorRunProgress(unsigned long now) {
  if (now - lastRunPrint >= RUN_PRINT_MS) {
    lastRunPrint = now;
    printRunProgress();
  }
}

// ---------------- Chay tien cho che do tu chay theo mau ----------------
bool motorDriveForward(uint8_t pwm) {
  return motorDriveLR(pwm, pwm);
}

// Ca 2 banh LUI (dao chieu so voi setDirections)
static void setDirectionsBack() {
  digitalWrite(MOTOR_L_INA, MOTOR_L_REVERSE ? HIGH : LOW);
  digitalWrite(MOTOR_L_INB, MOTOR_L_REVERSE ? LOW : HIGH);
  digitalWrite(MOTOR_R_INA, MOTOR_R_REVERSE ? HIGH : LOW);
  digitalWrite(MOTOR_R_INB, MOTOR_R_REVERSE ? LOW : HIGH);
}

// 1 banh: v > 0 TIEN, v < 0 LUI (|v| = PWM, kep PWM_MAX_DRIVE), v == 0 -> PHANH (INA = INB = HIGH, EN = 255:
// driver noi tat 2 dau dong co). Bo qua ben co chan bi khoa bao ve.
static void setWheelSigned(bool left, int16_t v) {
  if (sideFault(left)) return;
  uint8_t ina = left ? MOTOR_L_INA : MOTOR_R_INA;
  uint8_t inb = left ? MOTOR_L_INB : MOTOR_R_INB;
  uint8_t en  = left ? MOTOR_L_EN  : MOTOR_R_EN;
  bool rev = left ? MOTOR_L_REVERSE : MOTOR_R_REVERSE;
  if (v == 0) {
    digitalWrite(ina, HIGH);
    digitalWrite(inb, HIGH);
    analogWrite(en, 255);
    return;
  }
  bool fwd = v > 0;
  uint16_t p = fwd ? v : -v;
  if (p > PWM_MAX_DRIVE) p = PWM_MAX_DRIVE;            // Phanh nguoc can toi 200; nguoi goi tu kep
  bool aHigh = (fwd != rev);                          // Giong setDirections(): TIEN -> INA = !REVERSE
  digitalWrite(ina, aHigh ? HIGH : LOW);
  digitalWrite(inb, aHigh ? LOW : HIGH);
  analogWrite(en, (uint8_t)p);
}

void motorDriveSigned(int16_t left, int16_t right) {
  setWheelSigned(true, left);
  setWheelSigned(false, right);
  autoDrive = true;
}

// KHOA BANH thu dong (phanh noi tat) ca 2 banh
void motorBrake() {
  motorDriveSigned(0, 0);
}

bool motorDriveLR(uint8_t pwmLeft, uint8_t pwmRight) {
  return motorDriveLRDir(pwmLeft, pwmRight, true);
}

bool motorDriveLRDir(uint8_t pwmLeft, uint8_t pwmRight, bool forward) {
  if (sideFault(true) || sideFault(false)) return false;
  // Tran PWM_MAX_DRIVE = 255 (bam line theo PWM): uint8_t khong vuot duoc -> khong can kep. Nguoi goi tu kep.
  if (forward) setDirections(true, true);
  else         setDirectionsBack();
  analogWrite(MOTOR_L_EN, pwmLeft);
  analogWrite(MOTOR_R_EN, pwmRight);
  autoDrive = true;
  return true;
}

// Chan OUTPUT dang ghi muc nao thi doc lai phai dung muc do (chap GND/5V -> sai)
static bool pinReadsAsWritten(uint8_t pin) {
  uint8_t port = digitalPinToPort(pin);
  uint8_t mask = digitalPinToBitMask(pin);
  if ((*portModeRegister(port) & mask) == 0) return false;          // Khong con la OUTPUT
  bool wr = (*portOutputRegister(port) & mask) != 0;
  bool rd = (*portInputRegister(port) & mask) != 0;
  return wr == rd;
}

bool motorDriveCheck() {
  return pinReadsAsWritten(MOTOR_L_INA) && pinReadsAsWritten(MOTOR_L_INB) &&
         pinReadsAsWritten(MOTOR_R_INA) && pinReadsAsWritten(MOTOR_R_INB);
}

bool motorIsDriving() {
  return autoDrive || runMode != RUN_NONE;
}

uint8_t motorGetPwm() {
  return pwmTest;
}

uint8_t motorAdjustPwm(bool up) {
  if (up) pwmTest = ((uint16_t)pwmTest + PWM_STEP > PWM_MAX_TEST) ? PWM_MAX_TEST : pwmTest + PWM_STEP;
  else    pwmTest = (pwmTest < PWM_MIN_TEST + PWM_STEP) ? PWM_MIN_TEST : pwmTest - PWM_STEP;
  return pwmTest;
}

// Giu RIENG 1 chan HIGH, cac chan khac LOW -> do dien ap tai XY-160D.
// Voi ENA=HIGH va IN1=IN2=LOW (hoac IN=HIGH va ENA=LOW) dong co KHONG duoc quay.
void motorStartPinTest(uint8_t i) {
  if (i < 6 && drvFault[i]) {
    Serial.println(F(">> TU CHOI: chan nay dang bi khoa bao ve (xem [BAO VE]). Sua day roi reset bo mach."));
    printDriverFaults();
    return;
  }
  uint8_t pin = DIAG_PINS[i];
  digitalWrite(pin, HIGH);
  diagIdx = i;
  diagStart = millis();

  Serial.print(F(">> THU CHAN "));
  Serial.print(diagName(i));
  Serial.print(F(" (D"));
  Serial.print(pin);
  Serial.println(F(") = HIGH trong 5 s, MOI chan khac = LOW. Dong co KHONG duoc quay."));
  Serial.print(F("   Do tai chan "));
  Serial.print(diagName(i));
  Serial.println(F(" tren XY-160D so voi GND: dung la ~5 V; cac chan con lai ~0 V."));
  printPinState(i);
}

void motorDiagUpdate(unsigned long now) {
  if (diagIdx >= 0 && now - diagStart >= PIN_TEST_MS) {
    motorEndPinTest(F("het 5 s"));
  }
}
