#include <Arduino.h>
#include "config.h"
#include "LineSensor.h"
#include "Encoder.h"
#include "Motor.h"
#include "SpeedControl.h"
#include "SerialCommand.h"
#include "LineLearning.h"
#include "LineFollow.h"
#include "Obstacle.h"
#include "ServoArm.h"
#include "Sonar.h"
#include "R1Link.h"
#include "Diag.h"

// ============================================================================
// Robot SIC - Arduino Mega 2560 - Serial 115200
//
//  Module:  config.h        - chan phan cung + hang so
//           LineSensor      - line TRUOC A8..A15, line SAU A0..A7 (noi truc tiep)
//           Encoder         - 2 encoder, polling Timer5 20 kHz (ISR duy nhat)
//           Motor           - XY-160D, chay thu L/R/B, chan doan G/1..6
//           SpeedControl    - tu lay mau K, chay dong bo T
//           SerialCommand   - lenh Serial, dung khan cap S, stopAll()
//           LineLearning    - doc nut (chong doi), mau MATCH + ARM (giu lai, hien khong gan nut)
//           LineFollow      - D48 / D52 lay mau line TRUOC / SAU, D50 chay / dung bam line
//           Obstacle        - VL53L1X / VL53L0X (I2C D20/D21): vat can < 30 cm -> dung 4 s, lenh O
//           ServoArm        - servo D5 (Timer3): chay 840 us, vat can 2170 us, lenh J thu
//           Sonar           - 4 sieu am (1 truoc phai, 2 truoc trai, 3 sau trai, 4 sau phai): < 30 cm -> dung + khoa banh, lenh U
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

  // 2) Servo ve 840 us ngay khi khoi dong
  servoInit();

  // 2b) Line
  lineInit();
  sonarInit();
  r1Init();

  // 3) Encoder
  encoderInit();

  // 4) Nut nhan (chong doi)
  learnInit();

  Serial.begin(SERIAL_BAUD);
  diagInit();             // Ly do khoi dong lai (sut ap?), bat dau do RAM / vong loop
  printHelp();
  printDriverFaults();
  learnLoadSaved();       // Mau MATCH tu EEPROM (van DISARMED, dong co dung)
  lfLoadSaved();          // Hieu chuan bam line tu EEPROM (khong tu chay)
  obstInit();             // Cam bien khoang cach VL53L1X / VL53L0X (I2C D20/D21)
  Serial.println(F(">> Khoi dong xong. Moi chan dieu khien dong co = LOW (tru chan bi khoa bao ve), cho lenh."));
}

void loop() {
  diagLoop();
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

  // Nut: 0 = D48 lay mau TRUOC, 1 = D50 chay/dung, 2 = D52 lay mau SAU, 3..6 = nut 2..5 chay tu diem 2..5, 7 = nut 6 sang tru doi thu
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
      lfStart(true);                           // Lui (encoder) -> nua phai thay line -> xoay phai -> PID
    }
  } else if (button >= 3 && button <= 7) {
    // NUT 1 (D45) -> diem 2, NUT 3..5 (D51/D49/D47): chay toi thang DIEM 2..5; NUT 6 (D46): tru doi thu
    uint8_t startPoint = (uint8_t)(button - 1);  // 3..7 -> 2..6
    if (lfRunning()) {
      stopAll(F("nut chay"), false);
    } else {
      stopAll(F("bat dau bam line (nut 2..6)"), true);
      lfStart(true, startPoint);
    }
  }
  obstUpdate(now);
  sonarUpdate(now, lfSonarMask());
  r1Update(now);
  lfUpdate(now);
  learnUpdate(now, speedControlActive() || motorRunActive() || lfBusy());
}
