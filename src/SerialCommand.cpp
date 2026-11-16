#include "SerialCommand.h"
#include "config.h"
#include "LineSensor.h"
#include "Encoder.h"
#include "Motor.h"
#include "SpeedControl.h"
#include "LineLearning.h"

// ============================================================================
// Lenh Serial (go ky tu roi nhan Enter; khong phan biet hoa/thuong):
//   --- Dong co ---
//   L / R / B : chay TRAI / PHAI / CA HAI, PWM hien tai, toi da 2 s
//   + / -     : tang / giam PWM cho lan chay sau (buoc 20, 40..150)
//   S         : DUNG KHAN CAP (moi thu ve LOW)
//   --- Chan doan ---
//   G         : bang trang thai GPIO (che do, muc ghi, muc doc lai)
//   1..6      : giu RIENG 1 chan HIGH trong 5 s, cac chan khac LOW
//               1=ENA1(D8) 2=IN1(D6) 3=IN2(D7) 4=ENA2(D10) 5=IN3(D12) 6=IN4(A1 = D55)
//               (lenh 7 cu - do D11 - da bo)
//   W         : theo doi encoder 30 s khi QUAY BANH BANG TAY (dong co tat)
//   --- Dong bo toc do ---
//   K         : tu lay mau PWM -> toc do 2 banh
//   T         : chay dong bo 2 banh 2 s (can K truoc)
//   --- Hoc mau line (nut D51 = LINE TRUOC, D49 = LINE SAU, moi lan 3 s) ---
//   A         : ARM - cho phep chay thu khi MATCH (dang ARM: tai kich hoat)
//   N         : DISARM (va xoa FAULT)
//   M         : trang thai mau / so khop chi tiet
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
  motorFinishRun(reason, quiet);
}

void printHelp() {
  Serial.println(F("=== ROBOT SIC - TEST DONG CO + CHAN DOAN + ENCODER + LINE ==="));
  Serial.println(F("!!! KE BANH ROBOT KHOI MAT DAT TRUOC KHI CHAY DONG CO !!!"));
  Serial.println(F("XY-160D: kenh A ENA1=D8 IN1=D6 IN2=D7 | kenh B ENA2=D10 IN3=D12 IN4=A1(D55)"));
  Serial.print(F("Dong co TRAI = kenh "));
  Serial.print(LEFT_ON_CHANNEL_B ? 'B' : 'A');
  Serial.print(F(" | Dong co PHAI = kenh "));
  Serial.println(LEFT_ON_CHANNEL_B ? 'A' : 'B');
  Serial.println(F("Encoder: TRAI C1=D28 C2=D22 | PHAI C1=D26 C2=D24 (polling 20 kHz)"));
  Serial.println(F("Line: S0=D2 S1=D3 S2=D4 S3=D5 SIG=A0 | TRUOC=C8..C15 SAU=C0..C7"));
  Serial.println(F("Lenh (go roi Enter):"));
  Serial.println(F("  L / R / B = chay TRAI / PHAI / CA HAI (PWM hien tai, toi da 2 s)"));
  Serial.println(F("  + / -     = tang / giam PWM lan chay sau (40..150)"));
  Serial.println(F("  S         = DUNG KHAN CAP (khong can Enter)"));
  Serial.println(F("  G         = bang trang thai GPIO"));
  Serial.println(F("  1..6      = giu rieng 1 chan HIGH 5 s: 1=ENA1 2=IN1 3=IN2 4=ENA2 5=IN3 6=IN4"));
  Serial.println(F("  W         = theo doi encoder 30 s khi quay banh bang tay"));
  Serial.println(F("  K         = tu lay mau PWM -> toc do 2 banh (1.8 s)"));
  Serial.println(F("  T         = chay dong bo 2 banh 2 s (can K truoc; muc tieu theo PWM hien tai)"));
  Serial.print(F("  Nut D"));
  Serial.print(BUTTON_FRONT);
  Serial.print(F(" / D"));
  Serial.print(BUTTON_REAR);
  Serial.println(F(" = hoc mau LINE TRUOC / LINE SAU (3 s)"));
  Serial.println(F("  A = ARM (chay thu khi MATCH) | N = DISARM / xoa FAULT | M = trang thai mau"));
  Serial.println(F("  E = xem encoder | Z = xoa encoder ve 0"));
  Serial.println(F("  P = bat/tat in line | D = bang MIN/MAX/DELTA line | X = xoa MIN/MAX line"));
  Serial.println(F("  H = huong dan"));
  Serial.print(F("PWM hien tai: "));
  Serial.print(motorGetPwm());
  Serial.print(F("/255 | In line: "));
  Serial.println(linePrintEnabled() ? F("BAT") : F("TAT"));
}

static void handleCommand(const char *cmd) {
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
    case 'M': learnPrintStatus(); break;
    case 'E': printEncoders(); break;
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
