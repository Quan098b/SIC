#include "SerialCommand.h"
#include "config.h"
#include "LineSensor.h"
#include "Encoder.h"
#include "Motor.h"
#include "SpeedControl.h"
#include "LineLearning.h"
#include "LineFollow.h"
#include "Obstacle.h"
#include "ServoArm.h"
#include "Sonar.h"
#include "R1Link.h"
#include "Diag.h"

// ============================================================================
// Lenh Serial (go ky tu roi nhan Enter; khong phan biet hoa/thuong):
//   --- Dong co ---
//   L / R / B : chay TRAI / PHAI / CA HAI, PWM hien tai, toi da 2 s
//   + / -     : tang / giam PWM cho lan chay sau (buoc 20, 40..150)
//   S         : DUNG KHAN CAP (moi thu ve LOW)
//   --- Chan doan ---
//   G         : bang trang thai GPIO (che do, muc ghi, muc doc lai)
//   1..6      : giu RIENG 1 chan HIGH trong 5 s, cac chan khac LOW
//               1=ENA1 2=IN1 3=IN2 4=ENA2 5=IN3 6=IN4 (so chan: xem config.h / lenh H)
//   W         : theo doi encoder 30 s khi QUAY BANH BANG TAY (dong co tat)
//   --- Dong bo toc do ---
//   K         : tu lay mau PWM -> toc do 2 banh
//   T         : chay dong bo 2 banh 2 s (can K truoc)
//   --- Hoc mau line (2 nut BUTTON_LEARN / BUTTON_RUN trong config.h, moi lan 3 s) ---
//   A         : ARM - cho phep chay thu khi MATCH (dang ARM: tai kich hoat)
//   N         : DISARM (va xoa FAULT)
//   M         : trang thai mau / so khop chi tiet
//   C         : xoa mau da luu (RAM + EEPROM). Mau VALID tu luu EEPROM, nap lai khi khoi dong
//   (Khong dung tu "DISARM"/"STATUS" vi chua chu S = dung khan cap tuc thi)
//   --- Encoder ---
//   E : xem encoder | Z : dua bo dem ve 0
//   --- Line ---
//   P : bat/tat in 16 mat line | D : bang MIN/MAX/DELTA | X : xoa MIN/MAX
//   H : huong dan
// ============================================================================

static char cmdBuf[8];
static uint8_t cmdLen = 0;

// Dung moi thu (dong co, thu chan, theo doi encoder, hieu chuan, dong bo) - giu nguyen thu tu ban goc
void stopAll(const __FlashStringHelper *reason, bool quiet) {
  motorsOff();
  motorEndPinTest(reason);
  encoderWatchStop(reason);
  speedControlStop(reason);
  learnStop(reason);
  lfStop(reason);
  motorFinishRun(reason, quiet);
}

// In "nhan=D12" hoac "nhan=A1" (chan analog A0..A15 = D54..D69 tren Mega)
static void printPin(const __FlashStringHelper *label, uint8_t pin) {
  Serial.print(label);
  Serial.print('=');
  if (pin >= A0) {
    Serial.print('A');
    Serial.print(pin - A0);
  } else {
    Serial.print('D');
    Serial.print(pin);
  }
}

void printHelp() {
  Serial.println(F("=== ROBOT SIC - TEST DONG CO + CHAN DOAN + ENCODER + LINE ==="));
  Serial.println(F("!!! KE BANH ROBOT KHOI MAT DAT TRUOC KHI CHAY DONG CO !!!"));
  Serial.print(F("XY-160D: kenh A "));
  printPin(F("ENA"), DRV_ENA1); printPin(F(" IN1"), DRV_IN1); printPin(F(" IN2"), DRV_IN2);
  Serial.print(F(" | kenh B "));
  printPin(F("ENB"), DRV_ENA2); printPin(F(" IN3"), DRV_IN3); printPin(F(" IN4"), DRV_IN4);
  Serial.println();
  Serial.print(F("Dong co TRAI = kenh "));
  Serial.print(LEFT_ON_CHANNEL_B ? 'B' : 'A');
  Serial.print(F(" | Dong co PHAI = kenh "));
  Serial.println(LEFT_ON_CHANNEL_B ? 'A' : 'B');
  Serial.print(F("Encoder: TRAI "));
  printPin(F("C1"), ENC_LEFT_C1); printPin(F(" C2"), ENC_LEFT_C2);
  Serial.print(F(" | PHAI "));
  printPin(F("C1"), ENC_RIGHT_C1); printPin(F(" C2"), ENC_RIGHT_C2);
  Serial.println(F(" (polling 20 kHz)"));
  Serial.print(F("Line TRUOC (noi truc tiep):"));
  for (uint8_t i = 0; i < EYES_PER_LINE; i++) {
    Serial.print(F(" S"));
    Serial.print(i + 1);
    Serial.print('=');
    Serial.print('A');
    Serial.print(LINE_PINS[i] - A0);
  }
  Serial.print(F(" | Line SAU:"));
  for (uint8_t i = 0; i < EYES_PER_LINE; i++) {
    Serial.print(F(" S"));
    Serial.print(i + 1);
    Serial.print('=');
    Serial.print('A');
    Serial.print(REAR_LINE_PINS[i] - A0);
  }
  Serial.println();
  Serial.println(F("Lenh (go roi Enter):"));
  Serial.println(F("  L / R / B = chay TRAI / PHAI / CA HAI (PWM hien tai, toi da 2 s)"));
  Serial.println(F("  + / -     = tang / giam PWM lan chay sau (40..150)"));
  Serial.println(F("  S         = DUNG KHAN CAP (khong can Enter)"));
  Serial.println(F("  G         = bang trang thai GPIO"));
  Serial.println(F("  1..6      = giu rieng 1 chan HIGH 5 s: 1=ENA1 2=IN1 3=IN2 4=ENA2 5=IN3 6=IN4"));
  Serial.println(F("  W         = theo doi encoder 30 s khi quay banh bang tay"));
  Serial.println(F("  K         = tu lay mau PWM -> toc do 2 banh (1.8 s)"));
  Serial.println(F("  T         = chay dong bo 2 banh 2 s (can K truoc; muc tieu theo PWM hien tai)"));
  if (BUTTONS_ENABLED) {
    Serial.print(F("  Nut D"));
    Serial.print(BUTTON_LEARN);
    Serial.print(F(" = lay mau line TRUOC | Nut D"));
    Serial.print(BUTTON_LEARN_REAR);
    Serial.print(F(" = lay mau line SAU (moi thanh: lan 1 tren DEN, lan 2 tren TRANG) | Nut D"));
    Serial.print(BUTTON_RUN);
    Serial.println(F(" = chay / dung bam line"));
    Serial.println(F("  D40/D42/D44 = tin hieu tu R1 (GPIO4/5/6): R1 tha WIP -> doi 2 s -> sang tram tiep (lenh Y xem)"));
  } else {
    Serial.println(F("  Nut: CHUA NOI (tat)"));
  }
  Serial.println(F("  F         = chay / dung bam line (giong nut chay)"));
  Serial.println(F("  A = ARM (chay thu khi MATCH) | N = DISARM / xoa FAULT | M = trang thai mau"));
  Serial.println(F("  C = xoa mau line da luu (RAM + EEPROM)"));
  Serial.println(F("  E = xem encoder | Z = xoa encoder ve 0 | O = xem cam bien khoang cach | J = thu servo D5"));
  Serial.println(F("  U         = do 4 cam bien sieu am (1 truoc phai, 2 truoc trai, 3 sau trai, 4 sau phai)"));
  Serial.println(F("  Y         = xem tin tu R1 (D40/D42/D44 <- ESP32-S3 GPIO4/5/6): co tin / cam WIP / so lan dat"));
  Serial.println(F("  Q         = quay nhieu: gia lap R1 gap WIP -> thoi chan doi thu, TIEN ve lam nhiem vu"));
  Serial.println(F("  I         = DO QUANG LUI: lui cham, in so xung + mat thay den (dat moc LF_BK_*); S de dung"));
  Serial.println(F("  KP28 / KI4 / KD4.5 = chinh PID | V180 = PWM nen | KC0.7 = giam toc khi cua | KF0.05 = bu vong tron (am = nguoc) | KR = dao PID thanh SAU | KO150 / KB150 = lech cho dung tru khi TIEN / LUI (xung, am = dung som hon) | KP = xem (chi RAM)"));
  Serial.println(F("  P = bat/tat in line | D = bang MIN/MAX/DELTA line | X = xoa MIN/MAX line"));
  Serial.println(F("  H = huong dan"));
  Serial.print(F("PWM hien tai: "));
  Serial.print(motorGetPwm());
  Serial.print(F("/255 | In line: "));
  Serial.println(linePrintEnabled() ? F("BAT") : F("TAT"));
}

static void handleCommand(const char *cmd) {
  // Lenh chinh PID luc chay: KP<so> KI<so> KD<so> V<pwm>; "KP" / "KI" / "KD" khong so -> in gia tri
  if (cmd[0] == 'K' && cmd[1] == 'R' && cmd[2] == '\0') {   // KR: dao chieu PID thanh SAU
    lfTune('R', 0);
    return;
  }
  if (cmd[0] == 'K' && (cmd[1] == 'P' || cmd[1] == 'I' || cmd[1] == 'D' || cmd[1] == 'C' || cmd[1] == 'F' || cmd[1] == 'O' || cmd[1] == 'B')) {
    if (cmd[2] == '\0') lfPrintTune();
    else lfTune(cmd[1], atof(cmd + 2));
    return;
  }
  if (cmd[0] == 'V' && cmd[1] != '\0') {
    lfTune('V', atof(cmd + 1));
    return;
  }
  if (cmd[1] != '\0') {
    Serial.print(F(">> Lenh khong hop le: "));
    Serial.print(cmd);
    Serial.println(F(" (moi lenh la 1 ky tu). Go H de xem huong dan."));
    return;
  }
  char c = cmd[0];
  if (c >= '1' && c <= '6') {
    stopAll(F("bat dau thu chan"), true);
    motorStartPinTest((uint8_t)(c - '1'));
    return;
  }
  switch (c) {
    case 'L': stopAll(F("lenh moi"), true); motorStartRun(RUN_LEFT);  break;
    case 'R': stopAll(F("lenh moi"), true); motorStartRun(RUN_RIGHT); break;
    case 'B': stopAll(F("lenh moi"), true); motorStartRun(RUN_BOTH);  break;
    case '+':
    case '-':
      Serial.print(F(">> PWM cho lan chay sau = "));
      Serial.print(motorAdjustPwm(c == '+'));
      Serial.println(F("/255 (dong co dang chay KHONG doi toc do)"));
      break;
    case 'G': printGpioTable(); break;
    case 'W':
      stopAll(F("bat dau theo doi encoder"), true);
      encoderWatchStart();
      break;
    case 'K':
      stopAll(F("bat dau hieu chuan"), true);
      speedCalibrationStart();
      break;
    case 'T':
      stopAll(F("bat dau chay dong bo"), true);
      speedSyncStart();
      break;
    case 'A':
      if (learnReadyToArm() && !learnIsArmed()) stopAll(F("ARM"), true);   // Dung moi che do khac truoc khi ARM
      learnArm();                                                          // Hoac in ly do tu choi / tai kich hoat
      break;
    case 'N': learnDisarm(); break;
    case 'C':
      stopAll(F("xoa mau"), true);
      learnClearSaved();
      break;
    case 'M': learnPrintStatus(); lfPrintStatus(); diagPrint(); break;
    case 'F':                                   // Giong nut D37: chay / dung bam line
      if (lfRunning()) {
        stopAll(F("lenh F"), false);
      } else {
        stopAll(F("bat dau bam line"), true);
        lfStart(true);
      }
      break;
    case 'E': printEncoders(); break;
    case 'O': obstPrint(); break;
    case 'U': sonarPrint(); break;
    case 'Y': r1Print(); break;
    case 'Q': lfAnnoyReturn(); break;
    case 'I':
      stopAll(F("do quang lui"), true);
      lfMeasureBackup();
      break;
    case 'J':
      stopAll(F("thu servo"), true);
      servoTest();
      break;
    case 'Z':
      encZeroBoth();
      Serial.println(F(">> Da dua encoder trai/phai ve 0"));
      break;
    case 'P':
      Serial.println(lineTogglePrint() ? F(">> Bat in line") : F(">> Tat in line"));
      break;
    case 'D':
      Serial.println(lineToggleRange() ? F(">> Bat bang MIN/MAX/DELTA") : F(">> Tat bang MIN/MAX/DELTA"));
      break;
    case 'X':
      lineResetRange();
      Serial.println(F(">> Da xoa MIN/MAX line"));
      break;
    case 'H': printHelp(); break;
    default:
      Serial.print(F(">> Lenh khong hop le: "));
      Serial.print(cmd);
      Serial.println(F(". Go H de xem huong dan."));
  }
}

void serialCommandPoll() {
  while (Serial.available()) {
    char ch = (char)Serial.read();
    if (ch == 's' || ch == 'S') {          // Dung khan cap, khong cho Enter
      cmdLen = 0;
      stopAll(F("lenh S"), false);
      continue;
    }
    if (ch == '\r' || ch == '\n') {
      if (cmdLen > 0) {
        cmdBuf[cmdLen] = '\0';
        handleCommand(cmdBuf);
        cmdLen = 0;
      }
    } else if (ch != ' ' && cmdLen < sizeof(cmdBuf) - 1) {
      cmdBuf[cmdLen++] = (char)toupper(ch);
    }
  }
}
