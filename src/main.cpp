#include <Arduino.h>
#include "config.h"
#include "LineSensor.h"
#include "Encoder.h"
#include "Motor.h"
#include "SpeedControl.h"
#include "SerialCommand.h"
#include "LineLearning.h"

// ============================================================================
// Robot SIC - Arduino Mega 2560 - Serial 115200
//
//  Module:  config.h        - chan phan cung + hang so
//           LineSensor      - 16 mat line qua CD74HC4067
//           Encoder         - 2 encoder, polling Timer5 20 kHz (ISR duy nhat)
//           Motor           - XY-160D, chay thu L/R/B, chan doan G/1..7
//           SpeedControl    - tu lay mau K, chay dong bo T
//           SerialCommand   - lenh Serial, dung khan cap S, stopAll()
//           LineLearning    - hoc mau line bang nut D51 (truoc) / D49 (sau), so khop, chay thu khi ARM
//
// AN TOAN:
//  - Moi chan dieu khien dong co = LOW khi khoi dong / reset (motorInit() chay TRUOC TIEN).
//  - Chi chay khi co lenh Serial. Moi lan thu deu co gioi han thoi gian.
//  - S = DUNG KHAN CAP: tac dung ngay khi go, khong can Enter.
//  - Chay dong co bang PWM thap (mac dinh 80/255, toi da 150/255).
//  - Khong tu tang toc, khong tu dao chieu.
//  - KE BANH ROBOT KHOI MAT DAT truoc khi thu.
// ============================================================================

void setup() {
  // 1) Dong co DUNG truoc tien: moi chan dieu khien = LOW
  motorInit();

  // 2) Line
  lineInit();

  // 3) Encoder
  encoderInit();

  // 4) Nut hoc mau (mac dinh DISARMED, chua co mau -> dong co dung)
  learnInit();

  Serial.begin(SERIAL_BAUD);
  printHelp();
  printDriverFaults();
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

  // Nut hoc mau: dung moi thu (ke ca dong co dang chay) roi moi bat dau hoc
  int8_t button = learnPollButtons(now);
  if (button >= 0) {
    if (learnIsLearning()) {
      learnIgnorePress(button == 0);
    } else {
      stopAll(F("nut hoc mau"), true);
      learnStart(button == 0);
    }
  }
  learnUpdate(now, speedControlActive() || motorRunActive());
}
