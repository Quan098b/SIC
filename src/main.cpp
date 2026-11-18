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
//           LineSensor      - 16 mat line qua CD74HC4067
//           Encoder         - 2 encoder, polling Timer5 20 kHz (ISR duy nhat)
//           Motor           - XY-160D, chay thu L/R/B, chan doan G/1..6
//           SpeedControl    - tu lay mau K, chay dong bo T
//           SerialCommand   - lenh Serial, dung khan cap S, stopAll()
//           LineLearning    - doc nut (chong doi), mau MATCH + ARM (giu lai, hien khong gan nut)
//           LineFollow      - nut D36 hieu chuan line truoc, nut D37 chay / dung bam line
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

  // Nut: 0 = D36 hieu chuan line truoc, 1 = D37 chay / dung bam line
  int8_t button = learnPollButtons(now);
  if (button == 0) {
    bool whiteStep = lfCalNextIsWhite();    // Doc TRUOC stopAll (stopAll xoa trang thai cho buoc TRANG)
    stopAll(F("nut hieu chuan"), true);     // Dung moi thu (ke ca dang chay) truoc khi hieu chuan
    lfCalibrateStart(whiteStep);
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
