#include <Arduino.h>
#include "config.h"
#include "LineSensor.h"
#include "Encoder.h"
#include "Motor.h"
#include "SpeedControl.h"
#include "SerialCommand.h"
#include "LineLearning.h"
#include "LineFollow.h"

// ============================================================================
// Robot SIC - Arduino Mega 2560 - Serial 115200
//
//  Module:  config.h        - chan phan cung + hang so
//           LineSensor      - line TRUOC A0..A7, line SAU A8..A15 (noi truc tiep)
//           Encoder         - 2 encoder, polling Timer5 20 kHz (ISR duy nhat)
//           Motor           - XY-160D, chay thu L/R/B, chan doan G/1..6
//           SpeedControl    - tu lay mau K, chay dong bo T
//           SerialCommand   - lenh Serial, dung khan cap S, stopAll()
//           LineLearning    - doc nut (chong doi), mau MATCH + ARM (giu lai, hien khong gan nut)
//           LineFollow      - D48 / D52 lay mau line TRUOC / SAU, D50 chay / dung bam line
//
// AN TOAN:
//  - Moi chan dieu khien dong co = LOW khi khoi dong / reset (motorInit() chay TRUOC TIEN).
//  - Dong co chi chay khi co lenh Serial hoac nhan nut chay. Moi che do deu co gioi han thoi gian.
//  - S = DUNG KHAN CAP: tac dung ngay khi go, khong can Enter.
//  - PWM toi da 150/255.
//  - KE BANH ROBOT KHOI MAT DAT truoc khi thu L/R/B/K/T.
// ============================================================================

void setup() {
  // 1) Dong co DUNG truoc tien: moi chan dieu khien = LOW
  motorInit();

  // 2) Line
  lineInit();

  // 3) Encoder
  encoderInit();

  // 4) Nut nhan (chong doi)
  learnInit();

  Serial.begin(SERIAL_BAUD);
  printHelp();
  printDriverFaults();
  learnLoadSaved();       // Mau MATCH tu EEPROM (van DISARMED, dong co dung)
  lfLoadSaved();          // Hieu chuan bam line tu EEPROM (khong tu chay)
  Serial.println(F(">> Khoi dong xong. Moi chan dieu khien dong co = LOW (tru chan bi khoa bao ve), cho lenh."));
}

void loop() {
  serialCommandPoll();

  unsigned long now = millis();
  if (motorRunActive()) {
    if (motorRunExpired(now)) {
      stopAll(F("het 2 s"), false);
    } else {
      motorRunProgress(now);
    }
  }

  speedControlUpdate(now);
  motorDiagUpdate(now);
  encoderWatchUpdate(now);
  lineUpdate(now);

  // Nut: 0 = D48 lay mau line TRUOC, 1 = D50 chay / dung bam line, 2 = D52 lay mau line SAU
  int8_t button = learnPollButtons(now);
  if (button == 0 || button == 2) {
    uint8_t bar = (button == 0) ? 0 : 1;    // 0 = TRUOC, 1 = SAU
    bool whiteStep = lfCalNextIsWhite(bar); // Doc TRUOC stopAll (stopAll xoa trang thai cho buoc TRANG)
    stopAll(F("nut lay mau line"), true);   // Dung moi thu (ke ca dang chay) truoc khi lay mau
    lfCalibrateStart(bar, whiteStep);
  } else if (button == 1) {
    if (lfRunning()) {
      stopAll(F("nut chay"), false);
    } else {
      stopAll(F("bat dau bam line"), true);
      lfStart();
    }
  }
  lfUpdate(now);
  learnUpdate(now, speedControlActive() || motorRunActive() || lfBusy());
}
