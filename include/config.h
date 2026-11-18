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
// 18/11/2026 (bo Mega moi): S0..S3 chuyen tu D2..D5 sang chan digital thuong de danh D2..D10 cho PWM.
// S0..S3 chi can digital (khong can PWM); SIG phai la chan analog.
const uint8_t MUX_S0  = 49;
const uint8_t MUX_S1  = 51;
const uint8_t MUX_S2  = 53;
const uint8_t MUX_S3  = 52;
const uint8_t MUX_SIG = A0;

// Thu tu thanh da xac minh bang thu nghiem trang/den thuc te:
// 18/11/2026 (bo moi): thu that bang vach den - thanh tren C0..C7 phan ung, thanh tren C8..C15
// KHONG phan ung (nghi mat nguon / ho day). Nguoi dung chon: dung thanh C0..C7 lam LINE TRUOC.
//   LINE TRUOC: mat 1..8 -> C0..C7  |  LINE SAU: mat 1..8 -> C8..C15 (tam chua dung)
const uint8_t NUM_CHANNELS   = 16;
const uint8_t EYES_PER_LINE  = 8;
const uint8_t FRONT_BASE_CH  = 0;   // Kenh dau cua LINE TRUOC
const uint8_t REAR_BASE_CH   = 8;   // Kenh dau cua LINE SAU

// ---------------- XY-160D (driver dong co) ----------------
// Chan Arduino -> XY-160D, dat ten theo KENH cua driver (dung theo day thuc te):
//   Kenh A: ENA1, IN1, IN2 -> OUT1, OUT2  |  Kenh B: ENA2, IN3, IN4 -> OUT3, OUT4
// 18/11/2026: thay bo Mega moi, di day lai. ENA/ENB cung Timer1 (D11/D12); IN1..IN4 tren chan digital
// thuong (D34..D37) de danh D2..D10 cho PWM cac dong co khac. D13 khong dung (LED, bootloader nhay khi reset).
// KHONG dung D44..D46 cho ENA: Timer5 dang lay mau encoder (CTC) -> khong co PWM.
const uint8_t DRV_ENA1 = 12;   // ENA - PWM (Timer1 OC1B). Day thuc te (18/11/2026): ENA cam D12, ENB cam D11
const uint8_t DRV_IN1  = 32;
const uint8_t DRV_IN2  = 33;
const uint8_t DRV_ENA2 = 11;   // ENB - PWM (Timer1 OC1A)
const uint8_t DRV_IN3  = 34;
const uint8_t DRV_IN4  = 35;

// Dong co nao noi kenh nao - xac minh bang encoder (18/11/2026, day moi):
//   lenh kenh A lam encoder PHAI dem, kenh B lam encoder TRAI dem -> TRAI = kenh B, PHAI = kenh A.
const bool LEFT_ON_CHANNEL_B = true;

const uint8_t MOTOR_L_EN  = LEFT_ON_CHANNEL_B ? DRV_ENA2 : DRV_ENA1;
const uint8_t MOTOR_L_INA = LEFT_ON_CHANNEL_B ? DRV_IN3  : DRV_IN1;
const uint8_t MOTOR_L_INB = LEFT_ON_CHANNEL_B ? DRV_IN4  : DRV_IN2;
const uint8_t MOTOR_R_EN  = LEFT_ON_CHANNEL_B ? DRV_ENA1 : DRV_ENA2;
const uint8_t MOTOR_R_INA = LEFT_ON_CHANNEL_B ? DRV_IN1  : DRV_IN3;
const uint8_t MOTOR_R_INB = LEFT_ON_CHANNEL_B ? DRV_IN2  : DRV_IN4;

// Chieu quay co dinh cua tung dong co (dao bang phan mem, khong can doi day OUT).
//   false: INA = HIGH, INB = LOW  |  true: INA = LOW, INB = HIGH
// Do 18/11/2026 (day moi): banh TRAI tien khi IN3=LOW, IN4=HIGH (dao); banh PHAI tien khi IN1=HIGH, IN2=LOW.
const bool MOTOR_L_REVERSE = true;
const bool MOTOR_R_REVERSE = false;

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
const bool          SHOW_REAR      = false; // LINE SAU: tam chua dung (18/11/2026) - khong quet, khong in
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

// ---------------- 2 nut nhan ----------------
// Moi nut noi giua chan Digital va GND, dung INPUT_PULLUP (nhan = LOW).
// 18/11/2026: D36 = lay mau (hieu chuan) line TRUOC; D37 = chay / dung bam line.
const bool    BUTTONS_ENABLED = true;
const uint8_t BUTTON_LEARN = 36;              // Hieu chuan line TRUOC (kenh FRONT_BASE_CH..+7), luu EEPROM
const uint8_t BUTTON_RUN   = 37;              // Bat dau / dung bam line
const unsigned long BUTTON_DEBOUNCE_MS = 40;  // Chong doi 30..50 ms

// ---------------- Bam line bang thanh TRUOC (LineFollow) ----------------
// HIEU CHUAN 2 BUOC bang nut D36 (moi buoc lay TRUNG BINH + LECH CHUAN trong LF_CAL_MS, luu EEPROM ngay):
//   Buoc 1 - DEN  : dat thanh truoc TREN VACH DEN (che ca 8 mat), nhan D36.
//   Buoc 2 - TRANG: trong LF_CAL_WAIT_MS sau buoc 1, dat thanh truoc TREN NEN TRANG, nhan D36 lan nua.
//   Qua LF_CAL_WAIT_MS / lenh khac / nut D37 -> lan nhan D36 tiep theo lai la buoc DEN.
// Moi mat danh gia rieng; mat hong / nhieu / tuong phan thap bi LOAI, khong lam hong ca hieu chuan.
// Chay (D37) chi khi da co CA mau den va trang, va so mat hop le >= LF_MIN_VALID_EYES.
const unsigned long LF_CAL_MS          = 3000;
const unsigned long LF_CAL_WAIT_MS     = 60000;
const uint16_t      LF_CAL_MIN_SAMPLES = 100;   // It hon -> buoc do khong hop le
const uint16_t      LF_CAL_MAX_SAMPLES = 1500;  // Gioi han tich luy (khong tran tong binh phuong)
const int           LF_EYE_MIN_CONTRAST = 40;   // |trang - den| toi thieu (ADC)
const float         LF_EYE_NOISE_RATIO  = 4.0f; // |trang - den| >= 4 x lech chuan lon nhat cua mat do
const uint8_t       LF_EYE_MAX_STD      = 40;   // Lech chuan (trang hoac den) lon hon -> mat NHIEU, loai
const int           LF_ADC_RAIL_LO      = 5;    // Ca trang lan den <= 5 hoac >= 1018 -> nghi day ho / chap
const int           LF_ADC_RAIL_HI      = 1018;
const uint8_t       LF_MIN_VALID_EYES   = 3;    // It hon -> khong cho chay
// Phat hien line tung mat: d = (x - trang) / (den - trang), 0 = trang, 1 = den (dung ca khi den > trang).
const float         LF_EMA     = 0.4f;          // Loc so doc moi chu ky (0..1, nho = muot hon)
constexpr float         LF_ON      = 0.6f;          // d >= 0.6 -> mat BAT (thay den)
constexpr float         LF_OFF     = 0.4f;          // d <= 0.4 -> mat TAT (hysteresis)
const float         LF_NOISE   = 0.15f;         // d < 0.15 khong dua vao tinh vi tri
const uint8_t       LF_CONFIRM = 3;             // So chu ky lien tiep de xac nhan thay / mat line
// Vi tri = trung binh co trong so d cua (i - 3.5): -3.5 = S1 (trai) .. +3.5 = S8 (phai).
// Dieu khien PD (CHUA chinh tren duong dua that - can tinh chinh KP/KD/PWM)
const unsigned long LF_PERIOD_MS     = 10;     // Chu ky dieu khien
const uint8_t       LF_BASE_PWM      = 80;     // PWM nen 2 banh
const uint8_t       LF_MAX_PWM       = 140;    // Tran PWM moi banh (<= PWM_MAX_TEST)
const float         LF_KP            = 20.0f;  // PWM / don vi vi tri
const float         LF_KD            = 60.0f;  // PWM / (thay doi vi tri moi chu ky)
// CHE DO THU: khong thay line -> 2 banh DUNG va CHO line (khong ket thuc lan chay), thay lai -> chay tiep.
// false: khong thay line luc nhan D37 -> tu choi; mat line qua LF_LOST_MS -> ket thuc lan chay.
const bool          LF_TEST_MODE       = true;
const unsigned long LF_TEST_MAX_RUN_MS = 60000;  // Gom ca thoi gian dung cho line
// An toan
const unsigned long LF_LOST_MS        = 300;   // (Che do thuong) mat line qua thoi gian nay -> dung
const unsigned long LF_MAX_RUN_MS     = 30000; // (Che do thuong) moi lan chay toi da 30 s
const unsigned long LF_STALL_CHECK_MS = 1000;  // Sau khi bat dau quay bao lau thi kiem tra banh co quay
const unsigned long LF_STALL_WINDOW_MS = 500;
const long          LF_STALL_MIN_COUNTS = 60;  // Tong xung 2 banh moi cua so it hon -> ket/mat nguon
const unsigned long LF_PRINT_MS       = 250;   // In trang thai khi chay
// EEPROM hieu chuan bam line (sau vung mau LineLearning). Version 2: mau den/trang + lech chuan.
const int      EEPROM_LF_ADDR    = 256;
const uint16_t EEPROM_LF_MAGIC   = 0x4C46;     // "LF"
const uint8_t  EEPROM_LF_VERSION = 2;
static_assert(LF_MAX_PWM <= PWM_MAX_TEST && LF_BASE_PWM <= LF_MAX_PWM, "PWM bam line vuot muc an toan");
static_assert(LF_OFF < LF_ON && LF_ON <= 1.0f && LF_OFF > 0.0f, "Hysteresis bam line sai");

// Hoc mau: lay mau lien tuc dung LEARN_MS, roi kiem tra do on dinh tung mat
const unsigned long LEARN_MS        = 3000;
const uint16_t      LEARN_MIN_SAMPLES = 100;  // It hon -> INVALID
const uint16_t      LEARN_MAX_SAMPLES = 4000; // Gioi han tich luy (khong tran so)
const float         LEARN_MAX_STD_ADC = 12.0f;// Lech chuan tung mat lon hon -> khong on dinh
const int           LEARN_MAX_SPAN_ADC = 60;  // MAX-MIN tung mat lon hon -> khong on dinh
const int           LEARN_MIN_MEAN_ADC = 5;   // Trung binh ngoai [5, 1018] -> nghi ho day / bao hoa
const int           LEARN_MAX_MEAN_ADC = 1018;

// Luu mau vao EEPROM (Mega: 4096 byte, ~100.000 lan ghi moi o). Chi ghi khi hoc mau VALID.
// Moi thanh 1 vung rieng: TRUOC tai EEPROM_PATTERN_ADDR, SAU tai EEPROM_PATTERN_ADDR + STRIDE.
const int      EEPROM_PATTERN_ADDR    = 0;
const int      EEPROM_PATTERN_STRIDE  = 128;
const uint16_t EEPROM_PATTERN_MAGIC   = 0x5349;   // "SI"
const uint8_t  EEPROM_PATTERN_VERSION = 1;

// So khop: sai so chuan hoa tung mat e = |x - tb| / dung_sai,
//   dung_sai = max(MATCH_SIGMA_K * lech_chuan, MATCH_REL_TOL * tb, MATCH_MIN_TOL_ADC)
// Khung hop le khi MOI mat co e <= 1. Can MATCH_CONFIRM_FRAMES khung lien tiep de MATCH,
// MATCH_LOST_FRAMES khung lien tiep sai de mat MATCH.
const float         MATCH_SIGMA_K        = 4.0f;
const float         MATCH_REL_TOL        = 0.15f;
const float         MATCH_MIN_TOL_ADC    = 15.0f;
const unsigned long MATCH_PERIOD_MS      = 20;   // Chu ky quet 16 mat khi theo doi
const uint8_t       MATCH_CONFIRM_FRAMES = 5;    // ~100 ms
const uint8_t       MATCH_LOST_FRAMES    = 5;    // ~100 ms

// Chay thu khi MATCH (chi sau khi ARM)
const uint8_t       AUTO_RUN_PWM         = 80;    // PWM thap, khong vuot PWM_MAX_TEST
const unsigned long AUTO_RUN_MAX_MS      = 2000;  // Moi lan kich hoat toi da 2 s
const unsigned long AUTO_ENC_CHECK_MS    = 600;   // Sau thoi gian nay bat dau kiem tra encoder
const unsigned long AUTO_ENC_WINDOW_MS   = 200;   // Cua so kiem tra encoder dang quay
const long          AUTO_ENC_MIN_COUNTS  = 150;   // Tong xung TIEN toi thieu moi banh tu luc chay
const long          AUTO_ENC_MIN_WINDOW  = 100;   // Xung TIEN toi thieu moi banh trong moi cua so
const unsigned long AUTO_ENC_MAX_INVALID = 20;    // Chuyen trang thai loi toi da (2 banh)

static_assert(AUTO_RUN_PWM <= PWM_MAX_TEST, "AUTO_RUN_PWM vuot muc an toan PWM_MAX_TEST");
static_assert(AUTO_RUN_MAX_MS <= RUN_LIMIT_MS, "AUTO_RUN_MAX_MS phai <= 2 s");

// Kiem tra luc bien dich: nut khong trung chan nao dang dung
constexpr bool pinFreeForButton(uint8_t p) {
  return p != MUX_S0 && p != MUX_S1 && p != MUX_S2 && p != MUX_S3 && p != MUX_SIG &&
         p != DRV_ENA1 && p != DRV_IN1 && p != DRV_IN2 && p != DRV_ENA2 && p != DRV_IN3 &&
         p != DRV_IN4 &&
         p != ENC_LEFT_C1 && p != ENC_LEFT_C2 && p != ENC_RIGHT_C1 && p != ENC_RIGHT_C2 &&
         p != 0 && p != 1 &&                    // Serial USB
         !(p >= 44 && p <= 46);                 // PWM cua Timer5 (Timer5 dung cho encoder)
}
static_assert(BUTTON_LEARN != BUTTON_RUN, "Hai nut trung chan");
// ENA phai la chan PWM KHONG thuoc Timer5 (Timer5 dung cho encoder)
static_assert(!(DRV_ENA1 >= 44 && DRV_ENA1 <= 46) && !(DRV_ENA2 >= 44 && DRV_ENA2 <= 46),
              "ENA khong duoc dung D44..D46 (Timer5 dang lay mau encoder)");
static_assert(!BUTTONS_ENABLED || (pinFreeForButton(BUTTON_LEARN) && pinFreeForButton(BUTTON_RUN)),
              "Nut hoc mau trung chan dang dung");

// Kiem tra luc bien dich: chan line / driver / encoder khong trung nhau
constexpr uint8_t USED_PINS[] = {
  MUX_S0, MUX_S1, MUX_S2, MUX_S3, MUX_SIG,
  DRV_ENA1, DRV_IN1, DRV_IN2, DRV_ENA2, DRV_IN3, DRV_IN4,
  ENC_LEFT_C1, ENC_LEFT_C2, ENC_RIGHT_C1, ENC_RIGHT_C2
};
constexpr int NUM_USED_PINS = sizeof(USED_PINS) / sizeof(USED_PINS[0]);
constexpr bool pinDistinctFrom(int i, int j) {
  return j >= NUM_USED_PINS ? true : (USED_PINS[i] != USED_PINS[j] && pinDistinctFrom(i, j + 1));
}
constexpr bool allPinsDistinct(int i) {
  return i >= NUM_USED_PINS ? true : (pinDistinctFrom(i, i + 1) && allPinsDistinct(i + 1));
}
static_assert(allPinsDistinct(0), "Co chan line/driver/encoder bi trung nhau");
