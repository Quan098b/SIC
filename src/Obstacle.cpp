#include "Obstacle.h"
#include <Wire.h>
#include <VL53L0X.h>
#include <VL53L1X.h>
#include "config.h"

// ============================================================================
// CAM BIEN KHOANG CACH (VL53L1X hoac VL53L0X, tu nhan)
// ============================================================================
enum ChipType : uint8_t { CHIP_NONE, CHIP_L1X, CHIP_L0X };
static ChipType chip = CHIP_NONE;
static VL53L1X l1x;
static VL53L0X l0x;

static int lastMm = -1;                 // Lan do hop le gan nhat
static unsigned long lastMmMs = 0;
static uint8_t nearCnt = 0;             // So lan do lien tiep < nguong
static uint16_t badCnt = 0;             // So lan do loi / ngoai tam (de chan doan)
static uint16_t rawMm = 0;              // So do tho gan nhat (ke ca khong hop le)
static uint8_t  rawStatus = 255;        // VL53L1X range_status (0 = hop le) / VL53L0X: 0 = OK, 1 = loi
// 29/11: dong co / phanh 255 gay nhieu -> I2C treo, thu vien tu go nhung cam bien NGUNG DO -> xe chay qua tru.
// Khong co so do moi qua OBST_STALL_MS -> khoi dong lai cam bien (toi da 1 lan / OBST_REINIT_GAP_MS).
static const unsigned long OBST_STALL_MS = 150;
static const unsigned long OBST_REINIT_GAP_MS = 300;
static unsigned long lastDataMs = 0;    // Lan cuoi co so do moi (hop le hay khong)
static unsigned long lastReinitMs = 0;
static uint16_t reinitCnt = 0, i2cTimeoutCnt = 0;
static bool lastNearLogged = false;

static bool startChip() {
  if (chip == CHIP_L1X) {
    if (!l1x.init()) return false;
    l1x.setDistanceMode(VL53L1X::Short);
    l1x.setMeasurementTimingBudget(OBST_BUDGET_US);
    l1x.startContinuous(OBST_PERIOD_MS);
    return true;
  }
  if (chip == CHIP_L0X) {
    if (!l0x.init()) return false;
    l0x.setMeasurementTimingBudget(OBST_BUDGET_US);
    l0x.startContinuous(OBST_PERIOD_MS);
    return true;
  }
  return false;
}

void obstInit() {
  Wire.begin();
  Wire.setWireTimeout(3000, true);      // Day I2C ho -> khong treo chuong trinh
  Serial.print(F("[KC] Cam bien khoang cach (SDA=D20 SCL=D21): "));
  if (!OBST_ENABLED) {
    Serial.println(F("TAT (OBST_ENABLED = false)"));
    return;
  }
  l1x.setTimeout(100);
  if (l1x.init()) {
    l1x.setDistanceMode(VL53L1X::Short);          // Tam ngan (toi ~1.3 m), it nhieu anh sang
    l1x.setMeasurementTimingBudget(OBST_BUDGET_US);
    l1x.startContinuous(OBST_PERIOD_MS);
    chip = CHIP_L1X;
    lastDataMs = millis();
    Serial.println(F("VL53L1X OK"));
    return;
  }
  l0x.setTimeout(100);
  if (l0x.init()) {
    l0x.setMeasurementTimingBudget(OBST_BUDGET_US);
    l0x.startContinuous(OBST_PERIOD_MS);
    chip = CHIP_L0X;
    lastDataMs = millis();
    Serial.println(F("VL53L0X OK"));
    return;
  }
  Serial.println(F("KHONG TRA LOI -> kiem tra SDA->D20, SCL->D21, VIN 5V, GND. Robot van bam line, KHONG dung vat can."));
}

bool obstPresent() { return chip != CHIP_NONE; }

static void acceptReading(int mm, bool valid, unsigned long now) {
  if (valid && mm > 0 && mm < OBST_MAX_MM) {
    lastMm = mm;
    lastMmMs = now;
    if (mm < LF_OBST_STOP_MM) { if (nearCnt < 255) nearCnt++; }
    else nearCnt = 0;
  } else {
    lastMm = -1;                          // Ngoai tam / loi -> coi nhu khong co vat
    nearCnt = 0;
    if (badCnt < 65535) badCnt++;
  }
}

// Laser ngung tra so do -> khoi dong lai
static void watchdog(unsigned long now) {
  if (Wire.getWireTimeoutFlag()) {
    Wire.clearWireTimeoutFlag();
    if (i2cTimeoutCnt < 65535) i2cTimeoutCnt++;
  }
  if (now - lastDataMs < OBST_STALL_MS || now - lastReinitMs < OBST_REINIT_GAP_MS) return;
  lastReinitMs = now;
  bool ok = startChip();
  if (reinitCnt < 65535) reinitCnt++;
  nearCnt = 0;
  lastDataMs = now;                       // Cho 1 chu ky moi xet lai
  Serial.print(F("[KC] !!! Laser NGUNG DO > "));
  Serial.print(OBST_STALL_MS);
  Serial.print(F(" ms (nhieu I2C?) -> KHOI DONG LAI lan "));
  Serial.print(reinitCnt);
  Serial.println(ok ? F(": OK") : F(": THAT BAI"));
}

void obstUpdate(unsigned long now) {
  if (chip == CHIP_NONE) return;
  watchdog(now);
  if (chip == CHIP_L1X) {
    if (!l1x.dataReady()) return;
    lastDataMs = now;
    uint16_t mm = l1x.read(false);
    rawMm = mm;
    rawStatus = (uint8_t)l1x.ranging_data.range_status;
    bool ok = !l1x.timeoutOccurred() && l1x.ranging_data.range_status == VL53L1X::RangeValid;
    acceptReading(mm, ok, now);
  } else if (chip == CHIP_L0X) {
    if ((l0x.readReg(0x13) & 0x07) == 0) return;     // RESULT_INTERRUPT_STATUS: chua co so do moi
    lastDataMs = now;
    uint16_t mm = l0x.readRangeContinuousMillimeters();
    rawMm = mm;
    rawStatus = (!l0x.timeoutOccurred() && mm < 8190) ? 0 : 1;
    acceptReading(mm, !l0x.timeoutOccurred() && mm < 8190, now);
  }
}

int obstDistanceMm() {
  if (chip == CHIP_NONE) return -1;
  if (lastMm >= 0 && millis() - lastMmMs > 500) return -1;   // Lau khong co so do moi -> khong tin
  return lastMm;
}

bool obstNear() {
  bool n = chip != CHIP_NONE && nearCnt >= OBST_CONFIRM;
  if (n != lastNearLogged) {
    lastNearLogged = n;
    if (n) { Serial.print(F("[KC] thay vat ")); Serial.print(lastMm); Serial.println(F(" mm")); }
  }
  return n;
}

void obstPrint() {
  Serial.print(F("[KC] "));
  if (chip == CHIP_NONE) {
    Serial.println(F("Cam bien KHONG TRA LOI (SDA=D20 SCL=D21, VIN 5V, GND)."));
    return;
  }
  Serial.print(chip == CHIP_L1X ? F("VL53L1X") : F("VL53L0X"));
  Serial.print(F(" | khoang cach = "));
  int mm = obstDistanceMm();
  if (mm < 0) Serial.print(F("ngoai tam / khong co vat"));
  else { Serial.print(mm); Serial.print(F(" mm")); }
  Serial.print(F(" | nguong dung < "));
  Serial.print(LF_OBST_STOP_MM);
  Serial.print(F(" mm -> "));
  Serial.print(obstNear() ? F("CO VAT CAN") : F("khong"));
  Serial.print(F(" | tho="));
  Serial.print(rawMm);
  Serial.print(F(" mm trang thai="));
  Serial.print(rawStatus);
  if (chip == CHIP_L1X) {
    Serial.print(F(" ("));
    Serial.print(VL53L1X::rangeStatusToString((VL53L1X::RangeStatus)rawStatus));
    Serial.print(')');
  }
  Serial.print(F(" | lan do loi/ngoai tam: "));
  Serial.print(badCnt);
  Serial.print(F(" | so do moi cach "));
  Serial.print(millis() - lastDataMs);
  Serial.print(F(" ms | khoi dong lai: "));
  Serial.print(reinitCnt);
  Serial.print(F(" | I2C timeout: "));
  Serial.println(i2cTimeoutCnt);
}
