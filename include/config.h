#pragma once
// ============================================================================
// Robot SIC - cau hinh phan cung va hang so dung chung (Arduino Mega 2560)
//
// Chi chua HANG SO (const, lien ket noi bo moi file .cpp) -> khong gay multiple definition.
// Gia tri lay NGUYEN tu src/main.cpp ban truoc refactor (da kiem tra tren robot that).
// ============================================================================
#include <Arduino.h>

const unsigned long SERIAL_BAUD = 115200;

// ---------------- CD74HC4067 (cam bien line) ----------------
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

// ---------------- XY-160D (driver dong co) ----------------
// Chan Arduino -> XY-160D, dat ten theo KENH cua driver (dung theo day thuc te):
//   Kenh A: ENA1, IN1, IN2 -> OUT1, OUT2  |  Kenh B: ENA2, IN3, IN4 -> OUT3, OUT4
const uint8_t DRV_ENA1 = 8;    // PWM (Timer4). Doi tu D9 sang D8 (16/11/2026): D9 bi keo len HIGH khi ghi LOW, de INPUT.
const uint8_t DRV_IN1  = 6;
const uint8_t DRV_IN2  = 7;    // Nguoi dung xac nhan "in2 d7" (so do cu ghi D11)
const uint8_t DRV_ENA2 = 10;   // PWM (Timer2)
const uint8_t DRV_IN3  = 12;
const uint8_t DRV_IN4  = A1;   // A1 = D55. Doi tu D13 sang A1 (16/11/2026): D13 trung LED "L", bootloader nhay -> banh trai giat khi reset
const uint8_t OLD_IN2_PIN = 11; // Chi dung cho lenh 7 (do day), KHONG dieu khien dong co

// Dong co nao noi kenh nao - da xac minh bang encoder (16/11/2026):
//   lenh kenh A lam encoder PHAI (D26/D24) dem, kenh B lam encoder TRAI (D28/D22) dem,
//   nguoi dung xac nhan trai/phai bi doi ben -> dong co TRAI = kenh B, dong co PHAI = kenh A.
const bool LEFT_ON_CHANNEL_B = true;

const uint8_t MOTOR_L_EN  = LEFT_ON_CHANNEL_B ? DRV_ENA2 : DRV_ENA1;
const uint8_t MOTOR_L_INA = LEFT_ON_CHANNEL_B ? DRV_IN3  : DRV_IN1;
const uint8_t MOTOR_L_INB = LEFT_ON_CHANNEL_B ? DRV_IN4  : DRV_IN2;
const uint8_t MOTOR_R_EN  = LEFT_ON_CHANNEL_B ? DRV_ENA1 : DRV_ENA2;
const uint8_t MOTOR_R_INA = LEFT_ON_CHANNEL_B ? DRV_IN1  : DRV_IN3;
const uint8_t MOTOR_R_INB = LEFT_ON_CHANNEL_B ? DRV_IN2  : DRV_IN4;

// Chieu quay co dinh cua tung dong co (dao bang phan mem, khong can doi day OUT).
//   false: INA = HIGH, INB = LOW  |  true: INA = LOW, INB = HIGH
// Sau khi sua doi ben: nguoi dung chay B thay banh PHAI quay nguoc banh trai -> dao PHAI.
const bool MOTOR_L_REVERSE = false;
const bool MOTOR_R_REVERSE = true;

const uint8_t       PWM_START    = 80;     // PWM ban dau /255
const uint8_t       PWM_STEP     = 20;
const uint8_t       PWM_MIN_TEST = 40;
const uint8_t       PWM_MAX_TEST = 150;    // Tran khi chua xac nhan phan cung
const unsigned long RUN_LIMIT_MS = 2000;   // Moi lenh chay toi da 2 s
const unsigned long RUN_PRINT_MS = 500;    // In tien trinh encoder khi dang chay
const unsigned long PIN_TEST_MS  = 5000;   // Thu tung chan: giu HIGH 5 s
const unsigned long WATCH_MS     = 30000;  // Theo doi encoder quay tay: 30 s
const unsigned long WATCH_PRINT_MS = 100;  // In khi co thay doi, toi da 10 lan/s
const unsigned long WATCH_BEAT_MS  = 2000; // In nhac lai neu khong co gi thay doi

// ---------------- Encoder ----------------
const uint8_t ENC_LEFT_C1  = 28;
const uint8_t ENC_LEFT_C2  = 22;
const uint8_t ENC_RIGHT_C1 = 26;
const uint8_t ENC_RIGHT_C2 = 24;
// D22/24/26/28 (PORTA) khong co ngat ngoai / pin-change -> doc trang thai A/B
// bang polling trong ngat dinh thoi Timer5, 20 kHz (moi 50 us).
const unsigned long ENC_SAMPLE_HZ = 20000;
// Dau dem: robot DI TOI -> ca hai count tang (+). Da xac minh 16/11/2026: lenh B, hai banh
// cung chieu tien; encoder trai tho dem am, encoder phai tho dem duong.
const int8_t ENC_LEFT_SIGN  = -1;
const int8_t ENC_RIGHT_SIGN = +1;

// ---------------- Thong so doc line ----------------
const unsigned long REPORT_MS      = 200;  // Chu ky in line (dat 3000 khi can che tung mat)
const bool          SHOW_FRONT     = true; // In LINE TRUOC (S1..S8 trai->phai: da kiem tra thuc te)
const bool          SHOW_REAR      = true; // In LINE SAU   (S1..S8 trai->phai: da kiem tra thuc te)
const unsigned int  MUX_SETTLE_US  = 20;   // Cho tin hieu on dinh sau khi doi kenh
const uint8_t       ADC_SAMPLES    = 4;    // So lan doc lay trung binh moi kenh

// ---------------- Dong bo toc do 2 banh (K / T) ----------------
// Moi muc PWM = 1 lan chay RIENG 1.9 s (< 2 s), chi do 1.0..1.9 s khi toc do da on dinh
// (do thuc te: dong co can ~1 s de dat toc do on dinh), nghi 0.4 s giua cac muc.
const uint8_t CAL_N = 4;
const uint8_t CAL_PWM[CAL_N] = {60, 80, 100, 150};   // Tang dan (chi SpeedControl.cpp dung)
const unsigned long CAL_RUN_MS     = 1900;
const unsigned long CAL_MEAS_START = 1000;
const unsigned long CAL_PAUSE_MS   = 400;
const unsigned long CTRL_MS       = 20;    // Chu ky dieu khien 50 Hz
const unsigned long SYNC_PRINT_MS = 250;
const float KP_FACTOR = 0.5f;   // Kp = KP_FACTOR * (dPWM / d(xung/s)) lay tu bang hieu chuan
const float KI_FACTOR = 3.0f;   // Ki = KI_FACTOR * (dPWM / d(xung/s)) [1/s]
const float K_SYNC    = 0.05f;  // PWM bu cho moi xung lech tong giua hai banh
