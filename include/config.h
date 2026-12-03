#pragma once
// ============================================================================
// Robot SIC - cau hinh phan cung va hang so dung chung (Arduino Mega 2560)
//
// Chi chua HANG SO (const, lien ket noi bo moi file .cpp) -> khong gay multiple definition.
// Gia tri lay NGUYEN tu src/main.cpp ban truoc refactor (da kiem tra tren robot that).
// ============================================================================
#include <Arduino.h>

const unsigned long SERIAL_BAUD = 115200;

// ---------------- Cam bien line (noi TRUC TIEP, khong qua mux) ----------------
// 19/11/2026: bo mach CD74HC4067, 8 mat moi thanh noi thang vao chan analog.
// 25/11/2026 (nguoi dung): DOI SAU <-> TRUOC: thanh TRUOC = A8..A15 (S1 -> A8 ... S8 -> A15),
//                                         thanh SAU   = A0..A7  (S1 -> A0 ... S8 -> A7).
// Module: VCC -> 5V, GND -> GND (chung GND voi Mega). Bam line chi dung thanh TRUOC.
const uint8_t EYES_PER_LINE = 8;
const uint8_t LINE_PINS[EYES_PER_LINE]      = {A8, A9, A10, A11, A12, A13, A14, A15}; // Thanh TRUOC
const bool    REAR_LINE_ENABLED             = true;
const uint8_t REAR_LINE_PINS[EYES_PER_LINE] = {A0, A1, A2, A3, A4, A5, A6, A7};       // Thanh SAU

// ---------------- XY-160D (driver dong co) ----------------
// Chan Arduino -> XY-160D, dat ten theo KENH cua driver (dung theo day thuc te):
//   Kenh A: ENA1, IN1, IN2 -> OUT1, OUT2  |  Kenh B: ENA2, IN3, IN4 -> OUT3, OUT4
// 18/11/2026: thay bo Mega moi, di day lai. ENA/ENB cung Timer1 (D11/D12); IN1..IN4 tren chan digital
// thuong (D34..D37) de danh D2..D10 cho PWM cac dong co khac. D13 khong dung (LED, bootloader nhay khi reset).
// KHONG dung D44..D46 cho ENA: Timer5 dang lay mau encoder (CTC) -> khong co PWM.
// 21/11/2026 - SO DO MOI (nguoi dung gui): ENA = D4, ENB = D7, IN1 = D24, IN2 = D22, IN3 = D28, IN4 = D26.
//   D4 = Timer0 OC0B (PWM ~980 Hz, Timer0 van chay millis binh thuong), D7 = Timer4 OC4B (~490 Hz).
const uint8_t DRV_ENA1 = 4;    // ENA - PWM
const uint8_t DRV_IN1  = 24;
const uint8_t DRV_IN2  = 22;
const uint8_t DRV_ENA2 = 7;    // ENB - PWM
const uint8_t DRV_IN3  = 28;
const uint8_t DRV_IN4  = 26;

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
// 21/11/2026 (so do moi): nguoi dung bao CA 2 banh quay nguoc -> dao ca hai.
const bool MOTOR_L_REVERSE = false;
const bool MOTOR_R_REVERSE = true;

const uint8_t       PWM_START    = 80;     // PWM ban dau /255
const uint8_t       PWM_STEP     = 20;
const uint8_t       PWM_MIN_TEST = 40;
const uint8_t       PWM_MAX_TEST = 150;    // Tran khi chua xac nhan phan cung (lenh thu tay L/R/B/+/-, lui, xoay, khoa banh)
const uint8_t       PWM_MAX_DRIVE = 255;   // 26/11: tran khi BAM LINE (nguoi dung chon 80% cua 255)
const unsigned long RUN_LIMIT_MS = 2000;   // Moi lenh chay toi da 2 s
const unsigned long RUN_PRINT_MS = 500;    // In tien trinh encoder khi dang chay
const unsigned long PIN_TEST_MS  = 5000;   // Thu tung chan: giu HIGH 5 s
const unsigned long WATCH_MS     = 30000;  // Theo doi encoder quay tay: 30 s
const unsigned long WATCH_PRINT_MS = 100;  // In khi co thay doi, toi da 10 lan/s
const unsigned long WATCH_BEAT_MS  = 2000; // In nhac lai neu khong co gi thay doi

// ---------------- Encoder ----------------
// 21/11/2026 - SO DO MOI: TRAI C1 = D32, C2 = D30 | PHAI C1 = D36, C2 = D34.
const uint8_t ENC_LEFT_C1  = 32;
const uint8_t ENC_LEFT_C2  = 30;
const uint8_t ENC_RIGHT_C1 = 36;
const uint8_t ENC_RIGHT_C2 = 34;
// D30..D36 khong co ngat ngoai / pin-change -> doc trang thai A/B
// bang polling trong ngat dinh thoi Timer5, 20 kHz (moi 50 us).
const unsigned long ENC_SAMPLE_HZ = 20000;
// Dau dem: robot DI TOI -> ca hai count tang (+). Da xac minh 16/11/2026: lenh B, hai banh
// cung chieu tien; encoder trai tho dem am, encoder phai tho dem duong.
const int8_t ENC_LEFT_SIGN  = -1;
const int8_t ENC_RIGHT_SIGN = +1;

// ---------------- Thong so doc line ----------------
const unsigned long REPORT_MS      = 200;  // Chu ky in line (dat 3000 khi can che tung mat)
const uint8_t       ADC_SAMPLES    = 4;    // So lan doc lay trung binh moi mat (bo lan doc dau sau khi doi chan)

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
// 21/11/2026 (nguoi dung): D48 = lay mau line TRUOC, D52 = lay mau line SAU (moi thanh: lan 1 tren DEN,
// lan 2 tren TRANG), D50 = chay / dung bam line. (Module line 8 kenh analog quang tro.)
const bool    BUTTONS_ENABLED = true;
const uint8_t BUTTON_LEARN      = 48;         // Lay mau line TRUOC (A8..A15), luu EEPROM
const uint8_t BUTTON_RUN        = 50;         // Bat dau / dung bam line
const uint8_t BUTTON_LEARN_REAR = 52;         // Lay mau line SAU (A0..A7), luu EEPROM
// 29/11: 6 nut moi (noi chan <-> GND): 1 = D45, 2 = D53, 3 = D51, 4 = D49, 5 = D47, 6 = D46
const uint8_t BUTTON_START_P2   = 45;         // NUT 1 (D45; D53 nut 2 bi chap GND): chay nhu D50 nhung BO QUA DIEM 1 -> DIEM 2
const uint8_t BUTTON_START_P3   = 51;         // NUT 3: bo qua diem 1, 2 -> DIEM 3
const uint8_t BUTTON_START_P4   = 49;         // NUT 4: bo qua diem 1..3 -> DIEM 4
const uint8_t BUTTON_START_P5   = 47;         // NUT 5: bo qua diem 1..4 -> DIEM 5
const uint8_t BUTTON_START_OPP  = 46;         // NUT 6: TIEN thang bat line -> TIEN sang DIEM 2 DOI THU -> R1 dat -> LUI ve DIEM 1 DOI THU
// 28/11/2026: D40 / D42 / D44 KHONG con la nut - la 3 chan nhan tin hieu tu R1 (xem R1_PIN_*).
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
const float         LF_EMA     = 0.7f;          // 26/11: 0.4 -> 0.7 (bot tre khi bam line nhanh)
constexpr float         LF_ON      = 0.6f;          // d >= 0.6 -> mat BAT (thay den)
constexpr float         LF_OFF     = 0.4f;          // d <= 0.4 -> mat TAT (hysteresis)
const float         LF_NOISE   = 0.15f;         // d < 0.15 khong dua vao tinh vi tri
const uint8_t       LF_CONFIRM = 3;             // So chu ky lien tiep de xac nhan thay / mat line
// Vi tri = trung binh co trong so d cua (i - 3.5): -3.5 = S1 (trai) .. +3.5 = S8 (phai).
// LF_EYES_REVERSED = true: thanh lap nguoc (S1 nam ben PHAI robot) -> dao dau vi tri.
// 19/11/2026: chay that bi cua SAI chieu (dong co L/R/B da kiem tra dung) -> thanh C0-C7 lap nguoc.
// 21/11/2026: thanh moi A1..A8 chay that bi cua NGUOC -> dat false.
// 25/11/2026: sau khi doi sau <-> truoc, chay that PID bi NGUOC voi true -> false.
const bool          LF_EYES_REVERSED = false;
// THANH SAU (chay LUI): true neu S1 (A8) nam ben PHAI than robot. Vi tri tinh theo trai/phai THAN robot,
// nen khi lui van dung cong thuc: TRAI = nen + bu, PHAI = nen - bu. Neu chay lui bi cua NGUOC -> doi co nay.
// 21/11/2026: chay LUI that bi cua NGUOC -> dat true.
const bool          LF_REAR_EYES_REVERSED = true;   // 25/11: doi sau <-> truoc, PID nguoc voi false -> true
// 23/11/2026: nhan CHAY (D50 / D40 khi dung yen / lenh F): LUI THANG cho toi khi thanh TRUOC THAY LINE
// (LF_CONFIRM chu ky lien tiep) roi bam line ngay. Lui qua LF_BACKUP_MAX_MS ma chua thay -> DUNG HAN.
// (truoc: lui co dinh LF_BACKUP_MS, roi bam line bang thanh
// TRUOC (tien). Lay mau D48 (TRUOC) / D52 (SAU) giu nguyen, KHONG con quyet dinh huong chay.
// 26/11/2026: do QUANG LUI bang ENCODER (trung binh |xung| 2 banh), KHONG theo thoi gian:
//   0 .. LF_BK_IGNORE_COUNTS        : lui NHANH (LF_BACKUP_PWM), BO QUA line (o xuat phat)
//   LF_BK_SLOW_COUNTS ..             : lui CHAM (LF_BACKUP_SLOW_PWM) de dung sat vach, it troi
//   chi nhan line o NUA PHAI thanh TRUOC (than xe) -> PHANH -> xoay phai tai cho.
//   qua LF_BK_MAX_COUNTS (hoac LF_BACKUP_MAX_MS) ma chua thay -> dung han.
// CAC MOC XUNG CAN DO TREN SAN bang lenh I (lui cham, in so xung + mat thay den).
const long          LF_BK_IGNORE_COUNTS = 3000;   // Do 26/11 (lenh I): ra khoi o tim ~1350 xung
const long          LF_BK_SLOW_COUNTS   = 4000;   // Do 26/11: nua PHAI cham vach ~5000 xung -> cham truoc 1000
const long          LF_BK_MAX_COUNTS    = 6500;   // Vach ~5000 + du 1500
const uint8_t       LF_BACKUP_SLOW_PWM  = 72;    // (26/11 +20%: 60 -> 72)
// 01/12: NUT 6 - TIEN THANG ra khoi o (khong lui, khong xoay) toi khi mat giua thanh TRUOC thay line -> bam line TIEN
const uint8_t       LF_FWDSTART_PWM            = 115;   // PWM tien thang tim line
const long          LF_FWDSTART_IGNORE_COUNTS  = 1500;  // Bo qua line trong khoang nay (con trong o xuat phat)
const long          LF_FWDSTART_MAX_COUNTS     = 8000;  // Qua ma chua thay line -> dung han
const unsigned long LF_BACKUP_MAX_MS    = 6000;   // An toan theo thoi gian
const unsigned long LF_MEASURE_MAX_MS   = 10000;  // Lenh I: lui cham toi da 10 s
// Sau khi lui thay line: XOAY PHAI TAI CHO (banh TRAI tien, banh PHAI lui, dong bo quang duong) cho toi khi
// 1 trong 4 MAT GIUA (S3..S6) thay line (LF_CONFIRM chu ky) -> bam line PID. Qua LF_TURN_MAX_MS -> dung han.
const uint8_t       LF_PIVOT_PWM    = 84;       // (26/11 +20%: 70 -> 84) PWM banh chu (banh PHAI, lui) khi xoay
// TIM LAI LINE khi dang bam ma mat line (thay cho "dung cho line"):
//   line mat o ben nao -> XOAY TAI CHO ve ben do (LF_PIVOT_PWM) toi da LF_SEARCH_MS;
//   mat luc line o GIUA (|vi tri| < LF_SEARCH_CENTER) -> di thang cham LF_SEARCH_STRAIGHT_MS truoc (vach dut),
//   roi xoay PHAI. Chua thay -> quet nguoc ben kia toi da 2 x LF_SEARCH_MS -> van khong thay moi dung han.
const unsigned long LF_SEARCH_MS          = 1500;
const unsigned long LF_SEARCH_STRAIGHT_MS = 300;
const float         LF_SEARCH_CENTER      = 0.5f;
const uint8_t       LF_SEARCH_STRAIGHT_PWM = 72;   // (26/11 +20%: 60 -> 72)
const unsigned long LF_TURN_MAX_MS  = 3000;
const uint8_t       LF_MID_FIRST    = 2;        // Mat giua: S3 (chi so 2) ..
const uint8_t       LF_MID_LAST     = 5;        //           .. S6 (chi so 5)
// Lui THANG, DONG BO: banh CHU (LF_BACKUP_LEAD) chay PWM co dinh LF_BACKUP_PWM; banh con lai PI bam theo
// ca TOC DO lan TONG XUNG cua banh chu -> 2 banh di cung quang duong (khong lech huong).
// 23/11/2026: giam 20% so voi toi da: 150 -> 120; giam tiep 20%: 120 -> 96.
const uint8_t       LF_BACKUP_PWM    = 115;    // (26/11 +20%: 96 -> 115)
const uint8_t       LF_BACKUP_LEAD   = 1;       // 1 = banh PHAI lam chu (banh cham hon, do: cung PWM phai ~-30%)
const float         LF_BACKUP_INIT   = 0.8f;    // PWM ban dau banh theo = LF_BACKUP_PWM x 0.8 (banh trai nhanh hon)
const float         LF_BK_KPOS       = 0.05f;   // PWM / xung lech tong (P)
const float         LF_BK_KPOS_I     = 0.5f;    // PWM / (xung lech * s) (I) -> xoa lech tong ve 0
static_assert(LF_BACKUP_PWM <= PWM_MAX_TEST, "PWM lui vuot muc an toan");
// Dieu khien 2 VONG theo TOC DO encoder (20/11/2026):
//   Do thuc te (banh nhac len): PWM 80 -> ~3600-4300 xung/s, PWM 45 -> van ~2900-3400 xung/s
//   => giam PWM gan nhu khong lam cham banh. Nen dat TOC DO muc tieu va de vong trong tu tim PWM.
//   Vong ngoai - PID theo vi tri line e (-3.5..+3.5) -> corr (xung/s):
//     P = KP*e | I = KI*tich phan(e dt) (kep +-LF_I_MAX) | D = KD*de/dt (loc LF_D_ALPHA)
//     muc tieu TRAI = nen + corr, PHAI = nen - corr (e < 0: line lech trai -> re trai)
//     nen = LF_BASE_SPEED * (1 - LF_CURVE_SLOW*|e|/3.5), khong duoi LF_MIN_SPEED (vao cua cham lai)
//   Vong trong - PI toc do moi banh: PWM = I + LF_SPD_KP*(muc tieu - do), I += LF_SPD_KI*(..)*dt
// Muon CHAM hon / NHANH hon: chi doi LF_BASE_SPEED (va LF_MIN_SPEED).
// Chinh vong ngoai: KI = KD = 0, tang KP den khi bam duoc nhung lac -> them KD -> them KI nho.
const unsigned long LF_PERIOD_MS     = 10;      // Chu ky dieu khien
const float         LF_BASE_SPEED    = 1296.0f; // (23/11: 1000 -> 1200 -> 1080; 26/11 +20% -> 1296) Toc do nen (xung/s) khi line o giua
const float         LF_MIN_SPEED     = 648.0f;  // (540 -> +20% 648) Toc do nen thap nhat khi cua gat
const float         LF_MAX_SPEED     = 2333.0f; // (1944 -> +20% 2333) Tran toc do muc tieu moi banh
const float         LF_CURVE_SLOW    = 0.4f;    // 27/11: 0.5 -> 0.7; 28/11: -> 0.4 (da co bu vong tron). 0 = khong giam (lenh KC<so>)
// Moi lan BAT DAU bam line (vao line / tim lai line): toc do nen tu LF_RAMP_MIN x nen tang dan len 100 %
// trong LF_RAMP_MS -> xe kip thang hang voi line truoc khi chay nhanh (bot vong sau khi tim lai).
const unsigned long LF_RAMP_MS       = 300;     // 28/11: 600 -> 300 (cham qua)
const float         LF_RAMP_MIN      = 0.8f;    // 28/11: 0.6 -> 0.8
const float         LF_KP            = 324.0f;  // (270 -> +20% 324, giu do manh be lai theo toc do) (xung/s) / don vi vi tri
const float         LF_KI            = 130.0f;  // (108 -> +20% 130) (xung/s) / (don vi vi tri * s)
const float         LF_KD            = 9.7f;    // (8.1 -> +20% 9.7) (xung/s) / (don vi vi tri / s)
const float         LF_I_MAX         = 518.0f;  // (432 -> +20% 518) Gioi han khau I (xung/s, chong tich luy qua muc)
// Vong trong (toc do tung banh)
const uint8_t       LF_MAX_PWM       = 120;     // (26/11 +20%: 100 -> 120) Tran PWM vong toc do (khi LF_FOLLOW_PWM_MODE = false)
// 26/11/2026: BAM LINE THEO PWM (80% cua 255): banh TRAI = nen + bu, PHAI = nen - bu (PWM), kep 0..PWM_MAX_DRIVE.
// Vong toc do encoder khong dung o day: muc tieu gan toc do toi da thi 2 banh cung cham tran -> mat be lai.
// Khau I cua PID bu chenh lech 2 dong co. false -> quay ve bam line theo toc do (LF_BASE_SPEED...).
const bool          LF_FOLLOW_PWM_MODE = true;
const uint8_t       LF_FOLLOW_PWM      = 204;    // 80% x 255 - PWM nen khi line o giua (28/11: 204 -> 230; 29/11: -> 204 san minh, dung tru chuan)
const uint8_t       LF_FOLLOW_MIN_PWM  = 110;    // PWM nen thap nhat khi cua gat (LF_CURVE_SLOW)
const float         LF_PWM_KP          = 24.0f;  // 27/11 van vong nhe: 50 -> 32 -> 28; 29/11 lac nhe khi chay nhanh: -> 24. PWM / don vi vi tri (lenh KP<so>)
const float         LF_PWM_KI          = 3.0f;   // 27/11: 4 -> 10 (bu vong tron); 29/11: -> 3 vi da co LF_CIRCLE_FF bu vong tron, I cao = bu 2 lan -> lac (lenh KI<so>)
const float         LF_PWM_KD          = 7.0f;   // 27/11: 1.5 -> 3 -> 4; 29/11: -> 7 (chay nhanh hon, can giam dao dong). PWM / (don vi vi tri / s) (lenh KD<so>)
const float         LF_PWM_I_MAX       = 25.0f;  // PWM (29/11: 40 -> 25, I chi con sua lech nho)
const float         LF_SPD_KP        = 0.03f;   // PWM / (xung/s)
const float         LF_SPD_KI        = 0.15f;   // PWM / (xung/s * s)
const float         LF_SPD_START_PWM = 35.0f;   // Khau I ban dau moi lan bat dau quay (du luc khoi dong)
const unsigned long LF_SPD_WINDOW_MS = 20;      // Do toc do moi 20 ms
const float         LF_SPD_EMA       = 0.5f;    // Loc toc do do (0..1)
const float         LF_D_ALPHA       = 0.5f;   // Loc khau D (0..1, nho = muot hon, cham hon)
const float         LF_I_RESET_ERR   = 2.5f;   // |e| lon hon (sap mat line / cua gat) -> xoa I, khong tich them
// CHE DO THU: khong thay line -> 2 banh DUNG va CHO line (khong ket thuc lan chay), thay lai -> chay tiep.
// false: khong thay line luc nhan D37 -> tu choi; mat line qua LF_LOST_MS -> ket thuc lan chay.
const bool          LF_TEST_MODE       = true;
const unsigned long LF_TEST_MAX_RUN_MS = 200000; // 28/11: tran dau ITC 3 phut -> 200 s (khong tinh luc dung o vat can)
// An toan
const unsigned long LF_LOST_MS        = 300;   // (Che do thuong) mat line qua thoi gian nay -> dung
const unsigned long LF_MAX_RUN_MS     = 30000; // (Che do thuong) moi lan chay toi da 30 s
const unsigned long LF_STALL_CHECK_MS = 1000;  // Sau khi bat dau quay bao lau thi kiem tra banh co quay
const unsigned long LF_STALL_WINDOW_MS = 500;
const long          LF_STALL_MIN_COUNTS = 60;  // Tong xung 2 banh moi cua so it hon -> ket/mat nguon
const unsigned long LF_PRINT_MS       = 250;   // In trang thai khi chay (chi khi LF_LOG_PERIODIC)
// 28/11: TAT dong in dinh ky (moi dong ~200 ky tu chan vong dieu khien ~15 ms vi bo dem Serial nho).
// Chi in SU KIEN ngan (vao line, mat line, vat can, R1 tha, roi tram...). true = bat lai de chinh / do loi.
const bool          LF_LOG_PERIODIC   = false;
// ---------------- Cam bien khoang cach VL53L1X / VL53L0X (I2C, SDA = D20, SCL = D21) ----------------
// Dang bam line, vat can gan hon LF_OBST_STOP_MM -> DUNG HAN, servo len SERVO_PULSE_OBST.
// Chi chay lai khi nhan D40 (di tiep), D42 (lui) hoac D44 (tien) -> servo ve SERVO_PULSE_RUN CUNG LUC.
// Sau khi chay tiep: BO QUA vat can (khoi to, cam bien van thay) cho toi khi DA QUA no:
//   di du LF_OBST_MIN_TRAVEL xung encoder (TB 2 banh) VA khoang cach > LF_OBST_CLEAR_MM lien tuc LF_OBST_CLEAR_MS.
// Sau do moi theo doi de dung o vat can tiep theo.
const bool          OBST_ENABLED          = true;
const unsigned long OBST_PERIOD_MS        = 20;     // 26/11: 50 -> 20 ms (chay nhanh: bat vat can kip)
const unsigned long OBST_BUDGET_US        = 20000;  // VL53L1X: thoi gian do moi lan (20 ms = nhanh nhat o che do Short)
const int           OBST_MAX_MM           = 2000;   // Lon hon -> coi nhu khong co vat
const uint8_t       OBST_CONFIRM          = 2;      // 26/11: 3 -> 2 lan lien tiep (~40 ms) moi tinh la vat can
const int           LF_OBST_STOP_MM       = 300;    // Duoi 30 cm -> dung
const int           LF_OBST_CLEAR_MM      = 350;    // Xa hon 35 cm (tre 5 cm) -> da het vat can
const unsigned long LF_OBST_CLEAR_MS      = 300;    // ... lien tuc 0.3 s
// 01/12: luc CHAY QUA tru (nut 1/3/4/5 bo qua diem) xe chay nhanh -> 0.3 s "thoang" an mat khe giua 2 tru
//        -> 2 tru gop thanh 1 -> dem thieu -> dung qua 1 diem. Luc bo qua chi can thoang 80 ms.
const unsigned long LF_SKIP_CLEAR_MS      = 80;
const long          LF_OBST_MIN_TRAVEL    = 1500;   // Xung encoder toi thieu phai di sau khi chay tiep (CAN CHINH)
const bool          LF_OBST_WHEN_REVERSE  = true;   // 22/11/2026: cam bien lap BEN PHAI (nhin ngang) -> dung ca khi TIEN lan LUI

// ---------------- 4 cam bien sieu am (HC-SR04) ----------------
// 25/11/2026: 1 = truoc PHAI, 2 = truoc TRAI, 3 = sau TRAI, 4 = sau PHAI.
// Di TIEN (bam line tien / cua phai) -> kiem tra 1, 2; di LUI (lui dau luot / bam line lui) -> 3, 4.
// Vat < SONAR_STOP_MM (SONAR_CONFIRM lan lien tiep) -> DUNG + KHOA BANH (phanh); van do tiep, het vat (moi cam bien huong do
// > SONAR_CLEAR_MM, SONAR_CLEAR_CONFIRM lan lien tiep) -> TU DI TIEP. Nut D40 / D42 / D44 van dung duoc.
// D2, D3 thuoc Timer3 (servo) nhung dung lam chan DIGITAL thi khong anh huong.
const bool          SONAR_ENABLED  = true;
const uint8_t       SONAR_TRIG[4]  = {11, 10, 8, 3};
const uint8_t       SONAR_ECHO[4]  = {12, 9, 6, 2};
const int           SONAR_STOP_MM  = 350;     // Duoi 35 cm -> DUNG HAN + KHOA BANH (25/11: 10; 27/11: 30; 28/11: 15 -> 25; 29/11: 10 -> 30 -> 35 cm)
const int           SONAR_MIN_MM   = 20;      // Duoi 2 cm: HC-SR04 khong do duoc -> so do KHONG HOP LE (bo qua)
const unsigned long SONAR_MAX_US   = 3500;    // Cho echo toi da ~60 cm (29/11: 2900 -> 3500) (xa hon -> coi nhu khong co vat)
const unsigned long SONAR_GAP_MS   = 15;      // Cach nhau giua 2 lan phat (25/11: 25 -> 15 ms, phat hien som hon)
const uint8_t       SONAR_CONFIRM  = 2;       // So lan do lien tiep < nguong moi dung
const int           SONAR_CLEAR_MM = 380;     // Xa hon 38 cm (tre 3 cm so voi nguong dung) -> het vat, di tiep
const uint8_t       SONAR_CLEAR_CONFIRM = 4;  // So lan do lien tiep "het vat" moi cam bien (~0.2 s) -> di tiep
// KHOA BANH khi gap vat (sieu am): 1) PHANH NGUOC: moi banh cap xung NGUOC chieu dang quay (do encoder) toi khi
// |toc do| < LF_BRAKE_DONE_SPEED (toi da LF_BRAKE_MAX_MS). 2) GIU VI TRI: ghi vi tri encoder, banh bi day lech
// > LF_HOLD_DEADBAND xung -> dong co keo ve (P), trong vung chet -> phanh noi tat.
const uint8_t       LF_BRAKE_PWM        = 255;   // PWM phanh nguoc (26/11: 120 -> 200; 29/11: -> 255, chay nhanh hon van troi)
// Phanh xong -> KEO VE dung cho PHAT HIEN vat (vi tri encoder luc xac nhan, tru doan da di trong
// LF_DETECT_LATENCY_S do do / xac nhan) roi khoa banh. Troi bao nhieu cung quay ve.
const bool          LF_LOCK_RETURN      = true;
// Servo chi LEN khi xe da DUNG YEN tai cho phat hien (2 banh trong vung chet LF_SERVO_SETTLE_MS),
// toi da LF_SERVO_WAIT_MS sau khi phat hien -> canh tay khong quet vao vat khi xe con troi / dang keo ve.
const unsigned long LF_SERVO_SETTLE_MS  = 150;
const unsigned long LF_SERVO_WAIT_MS    = 1000;
const float         LF_DETECT_LATENCY_S = 0.04f;
// 29/11: DO LECH cho dung o LOAD PORT (xung encoder, theo chieu dang chay): sau khi keo ve diem laser thay
// mep hop, di them doan nay roi moi khoa + nang servo. Servo dap TRUOC hop (chua toi) -> tang (+);
// dap QUA hop -> giam (-). Chinh luc chay bang lenh KO<so> (vd KO150, KO-100). Chi ap dung cho tru, khong cho sieu am.
const long          LF_PORT_OFFSET_COUNTS = 0;       // Khi dung luc TIEN (lenh KO)
// Khi LUI laser thay MEP KIA cua hop -> can do lech rieng (lenh KB). + = dung xa hon theo chieu LUI.
const long          LF_PORT_OFFSET_REV_COUNTS = 0;
const unsigned long LF_BRAKE_MAX_MS     = 250;
const float         LF_BRAKE_DONE_SPEED = 250.0f;// xung/s
const long          LF_HOLD_DEADBAND    = 15;    // xung
const float         LF_HOLD_KP          = 0.6f;  // PWM / xung lech
const uint8_t       LF_HOLD_MIN_PWM     = 35;    // Du luc thang ma sat khi keo ve
const uint8_t       LF_HOLD_MAX_PWM     = 120;   // 29/11: 90 -> 120 (keo ve diem phat hien du luc)
// 29/11: banh dang keo ve ma KHONG nhuc nhich (ma sat > luc keo) -> TANG DAN luc keo (+LF_HOLD_BOOST_STEP PWM
// moi chu ky) toi LF_HOLD_MAX_PWM. Da keo het luc ma van khong nhuc nhich qua LF_HOLD_STUCK_MS -> nhan vi tri
// hien tai, PHANH NOI TAT banh do (truoc: banh do bi cap PWM yeu mai -> 1 banh khoa, banh kia long).
const uint8_t       LF_HOLD_BOOST_STEP  = 3;
const float         LF_HOLD_STUCK_SPEED = 60.0f; // xung/s: cham hon muc nay = khong nhuc nhich
const unsigned long LF_HOLD_STUCK_MS    = 200;

// ---------------- Tin tu R1 (ESP32-S3 tren R2, ESP-NOW) ----------------
// 3 chan 3.3 V, mac dinh 1, kich = 0. Doc INPUT (KHONG keo len 5 V). Nen co keo len 10 kOhm ve 3.3 V
// tren ESP32-S3 (luc no reset cac chan tha noi). NOI CHUNG GND.
// 28/11/2026: day ESP32-S3 thuc te cam D40 / D42 / D44.
const uint8_t       R1_PIN_VALID   = 40;   // <- ESP32-S3 GPIO4: 0 = co tin tu R1, 1 = mat song
const uint8_t       R1_PIN_HOLD    = 42;   // <- ESP32-S3 GPIO5: 0 = R1 dang cam WIP
const uint8_t       R1_PIN_PLACED  = 44;   // <- ESP32-S3 GPIO6: doi muc moi lan R1 dat xong 1 WIP
const unsigned long R1_READ_MS     = 5;    // Doc moi 5 ms
const uint8_t       R1_DEBOUNCE    = 3;    // 3 lan doc giong nhau lien tiep (~15 ms) moi nhan muc moi
// O LOAD PORT (vat can laser) - dong bo R2_STRATEGY.md muc 4.4 (G:/SIC/RobotR1/CODE/CODE/R2_AMHS):
//   servo len (tram READY) -> ghi muc GPIO6 -> GIU tram:
//   * GPIO4 = 0 va GPIO6 DOI MUC (R1 THA WIP tren die) -> doi LF_PORT_PLACED_SETTLE_MS (2 s)
//     -> servo ve 840 + sang tram tiep theo.
//   KHONG bo tram theo thoi gian (28/11 nguoi dung): R1 PHAI dat xong moi roi tram.
//   Nut D40 / D42 / D44 van dung duoc (luc tap).
const unsigned long LF_PORT_PLACED_SETTLE_MS = 2000;
// 29/11: ROI TRU KHI R1 GAP (D42 tu "khong cam" -> "dang cam") thay vi khi R1 tha (D44).
// Den tru ma R1 dang cam san -> cho R1 nha roi gap lai moi di. false = roi tru khi R1 tha nhu cu.
const bool          LF_PORT_LEAVE_ON_GRAB = false;  // 29/11 (sau): tat, dung con thoi R1 dat ben duoi
// Den tru thu may thi DUNG HAN, khong roi nua (0 = khong gioi han). 29/11: dung o tru 2.
const uint8_t       LF_PORT_LAST          = 0;
// 29/11: CON THOI 2 diem. Diem 1 (tru dau tien) -> R1 DAT (D44 doi muc) -> giu LF_PORT_PLACED_SETTLE_MS
// -> TIEN sang diem 2 -> R1 DAT -> giu -> LUI (thanh SAU) ve diem 1 -> ... lap lai. Can thanh SAU da lay mau (D52).
// 29/11 (them): ve lai DIEM 1 (tu diem 2) ma R1 DANG CAM (D42) -> TIEN, BO QUA diem 2, dung o DIEM 3 (tru sau
// diem 2). DIEM 3: R1 DAT -> giu 2 s -> LUI sang doi thu PHONG TOA (LF_BLOCK_*) -> R1 DANG CAM -> TIEN ve,
// bo qua moi tru toi khi qua DIEM 3 (nho bang encoder) -> dung o DIEM 4 -> sau do lap quay nhieu (dat -> lui chan ...).
const bool          LF_PORT_PINGPONG      = true;
// Sieu am o / ngay sau Load Port: ghi MOC khoang cach phia truoc luc servo len (co the dang thay chinh hop
// Load Port). Chi coi la VAT CAN MOI khi gan hon moc >= LF_PORT_SONAR_MARGIN_MM (va < SONAR_STOP_MM).
// Dang giu tram: sieu am KHONG khoa lai banh, chi CHAN viec roi tram (thoang LF_PORT_CLEAR_MS moi di).
const int           LF_PORT_SONAR_MARGIN_MM = 50;
const unsigned long LF_PORT_BASE_DELAY_MS   = 300;   // Cho sieu am do vai lan sau khi xe dung roi moi lay moc
const unsigned long LF_PORT_CLEAR_MS        = 300;   // 28/11 nguoi dung: R1 tha thanh cong -> doi 2 s moi sang tram moi
// DI 1 CHIEU tren track (28/11 nguoi dung): khong bam line LUI bang thanh SAU (nut D42 tat).
// Lui luc XUAT PHAT (ra khoi o, bat line) van giu.
const bool          LF_ONE_DIRECTION = true;
// Line la VONG TRON (O 4.1 m): tien thi vong sang PHAI, lui (cung huong than xe) thi duoi xe cung vong ve
// PHAI -> CA 2 CHIEU banh PHAI (phia trong vong) di cham hon. Bu san: trai = nen*(1+FF), phai = nen*(1-FF);
// PID chi con sua phan lech nho. FF ~ (nua khoang cach 2 banh) / ban kinh vong (vd 100 mm / 2050 mm = 0.05).
// Lenh KF<so> de chinh luc chay (vd KF0.07). Xe van vang ra ngoai vong -> tang; bi keo vao trong -> giam.
const float         LF_CIRCLE_FF      = 0.05f;

// ---------------- Che do QUAY NHIEU doi thu (28/11/2026) ----------------
// D50: lui ra khoi o + xoay phai nhu cu -> LUI bam line bang thanh SAU sang phia doi thu
//   (KHONG dung o tru: tru ben do la cua doi thu; chi in vi tri tung tru di qua)
// -> sieu am SAU thay doi thu < SONAR_STOP_MM -> DUNG + KHOA BANH, dung yen chan duong
// -> R1 GAP WIP (GPIO4 = 0 va GPIO5 = 0) -> TIEN bam line bang thanh TRUOC ve lam nhiem vu.
//    Luc ve BO QUA moi tru cho toi khi ve lai MOC luc bat dau lui (encoder), tu do dung o tru nhu cu.
// SAU MOI LAN DAT (R1 tha + 2 s): LUI lai sang doi thu chan tiep -> R1 gap -> TIEN ve, BO QUA moi tru toi khi
//   qua tru vua dat LF_OBST_MIN_TRAVEL xung -> dung o tru TIEP THEO. Lap lai toi het tran.
// Lenh Q (Serial) = gia lap "R1 gap" (thu khi chua co R1). false = chay thang nhiem vu nhu truoc.
const bool    LF_ANNOY_MODE        = false;  // 29/11: TAT - chua sang doi thu, chay tru 1 -> tru 2 truoc
const uint8_t LF_ANNOY_REV_PWM     = 255;   // PWM nen khi LUI sang doi thu (28/11: 150 -> 190 -> 225 -> 255)
const uint8_t LF_HOME_PWM          = 255;   // PWM nen khi TIEN ma con XA tru can dung (khong can bat tru -> toi da)
// VE DUNG TRU: xe GHI VI TRI moi tru laser thay (encoder, ca luc lui lan luc tien) -> biet tru tiep theo o dau
// (chua thay thi doan bang khoang cach TB giua cac tru). Con xa > LF_APPROACH_COUNTS -> LF_HOME_PWM;
// gan toi -> LF_APPROACH_PWM de laser bat chuan, phanh + keo ve dung cho. Chua biet gi -> LF_FOLLOW_PWM.
const uint8_t LF_APPROACH_PWM      = 170;   // PWM nen khi sap toi tru (de dung chuan)
const long    LF_APPROACH_COUNTS   = 1000;  // Bat dau cham lai khi con cach tru du kien bay nhieu xung
// 29/11: SAN MINH di cham cho dung chuan, SAN DOI THU di nhanh. Tien ve ma da toi gan DIEM 1 (cach
// LF_OWN_SIDE_MARGIN xung, nho bang encoder) -> PWM toi da LF_OWN_PWM. Lui sang doi thu van LF_ANNOY_REV_PWM.
const uint8_t LF_OWN_PWM           = 204;   // 80%
const long    LF_OWN_SIDE_MARGIN   = 1500;
// 29/11: DIEM 4, 5 chua toi bao gio -> du doan vi tri = DIEM 3 + k x (khoang cach TB diem 1..3), cach du doan
// LF_PRED_APPROACH_COUNTS xung (hoac da qua du doan) -> LF_APPROACH_PWM de laser bat chuan, servo dap trung.
const long    LF_PRED_APPROACH_COUNTS = 1500;
// 29/11: DIEM CUOI cua minh: R1 THA -> giu 2 s -> LUI (thanh SAU) sang san doi thu: bo qua tru minh toi khi qua
// DIEM 1 (cach LF_OWN_SIDE_MARGIN, nho bang encoder) -> dung o tru DOI THU dau tien, servo DAP, dung luon.
const uint8_t LF_LAST_OWN_POINT    = 5;     // 0 = tat (lap quay nhieu mai)
const uint8_t LF_ATTACK_PWM        = 204;   // PWM nen khi da sang san doi thu, tim tru de dap (can dung chuan)
const long    LF_POST_MERGE        = 700;   // 2 lan thay cach nhau < bay nhieu xung = cung 1 tru
// Xoay phai xong xe con gan VUONG GOC voi line (thanh SAU nam xa line) -> TIEN bam line them doan nay cho
// xe nam THANG theo line roi moi doi sang thanh SAU de lui (khong phai xoay tim nua vong).
const long    LF_ANNOY_ALIGN_COUNTS = 2000; // Xung tien toi thieu (va line o giua thanh TRUOC) truoc khi lui
const float   LF_ANNOY_ALIGN_POS    = 1.0f; // |vi tri line| < gia tri nay = da nam thang
const bool    LF_ANNOY_CHASE       = false; // true = doi thu di khoi thi lui tiep bam theo; false = dung yen tai cho
// 29/11: PHONG TOA doi thu. Lui sang, sieu am SAU < LF_BLOCK_STOP_MM -> DUNG + KHOA BANH (LF_BLOCK_PAUSE_MS)
// -> LUI TU TU (LF_BLOCK_CREEP_PWM) toi khi < LF_BLOCK_NEAR_MM -> KHOA BANH dung chan toi khi R1 DANG CAM.
const int           LF_BLOCK_STOP_MM   = 500;    // 50 cm: thay doi thu -> dung
const int           LF_BLOCK_NEAR_MM   = 200;    // 15 cm: sat doi thu -> khoa banh phong toa
const uint8_t       LF_BLOCK_CREEP_PWM = 120;    // PWM nen luc nhich lai gan (>= LF_FOLLOW_MIN_PWM)
const unsigned long LF_BLOCK_PAUSE_MS  = 500;    // Dung o 50 cm bao lau roi moi nhich
const long    LF_ANNOY_HOME_MARGIN = 0;     // Xung: >0 = bat dau nhan tru SOM hon moc chung ay xung (<0 = muon hon)

// ---------------- Servo (D5, Timer3 phan cung) ----------------
// Dang chay: SERVO_PULSE_RUN. Gap vat can: dung han, SERVO_PULSE_OBST. Nhan D40 / D42 / D44:
// servo ve SERVO_PULSE_RUN dong thoi robot chay.
const uint8_t       SERVO_PIN        = 5;
const uint16_t      SERVO_PULSE_RUN  = 840;    // us - dang di
const uint16_t      SERVO_PULSE_90   = 1500;   // us - giu lai, khong dung
const uint16_t      SERVO_PULSE_OBST = 2170;   // us - gap vat can
const unsigned long SERVO_MOVE_MS    = 700;    // Chi dung cho lenh thu J

// EEPROM hieu chuan line (sau vung mau LineLearning): thanh TRUOC tai EEPROM_LF_ADDR,
// thanh SAU tai EEPROM_LF_ADDR + EEPROM_LF_STRIDE.
const int      EEPROM_LF_ADDR    = 256;
const int      EEPROM_LF_STRIDE  = 64;
const uint16_t EEPROM_LF_MAGIC   = 0x4C46;     // "LF"
const uint8_t  EEPROM_LF_VERSION = 7;     // 7: TRUOC = A8..A15, SAU = A0..A7 -> lay mau lai ca 2
static_assert(LF_MAX_PWM <= PWM_MAX_TEST, "PWM bam line vuot muc an toan");
static_assert(LF_FOLLOW_PWM <= PWM_MAX_DRIVE && LF_FOLLOW_MIN_PWM <= LF_FOLLOW_PWM, "PWM bam line sai");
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
  return !(p >= A0 && p <= A15) &&              // 16 mat line (TRUOC A8..A15, SAU A0..A7)
         p != 20 && p != 21 &&                  // I2C cam bien khoang cach (SDA, SCL)
         p != SERVO_PIN && p != 2 && p != 3 &&  // Servo D5 (Timer3; D2, D3 cung Timer3)
         p != 11 && p != 12 && p != 10 && p != 9 && p != 8 && p != 6 &&   // Sieu am (D2, D3 o tren)
         p != R1_PIN_VALID && p != R1_PIN_HOLD && p != R1_PIN_PLACED &&    // Tin tu R1
         p != DRV_ENA1 && p != DRV_IN1 && p != DRV_IN2 && p != DRV_ENA2 && p != DRV_IN3 &&
         p != DRV_IN4 &&
         p != ENC_LEFT_C1 && p != ENC_LEFT_C2 && p != ENC_RIGHT_C1 && p != ENC_RIGHT_C2 &&
         p != 0 && p != 1 &&                    // Serial USB
         true;                                  // D44..D46 lam NUT (INPUT) duoc: chi cam xuat PWM (Timer5 = encoder)
}
constexpr uint8_t ALL_BUTTONS[] = {BUTTON_LEARN, BUTTON_RUN, BUTTON_LEARN_REAR, BUTTON_START_P2,
                                   BUTTON_START_P3, BUTTON_START_P4, BUTTON_START_P5, BUTTON_START_OPP};
constexpr int NUM_ALL_BUTTONS = sizeof(ALL_BUTTONS) / sizeof(ALL_BUTTONS[0]);
constexpr bool buttonsDistinct(int i, int j) {
  return i >= NUM_ALL_BUTTONS ? true
       : j >= NUM_ALL_BUTTONS ? buttonsDistinct(i + 1, i + 2)
       : (ALL_BUTTONS[i] != ALL_BUTTONS[j] && buttonsDistinct(i, j + 1));
}
constexpr bool buttonsFree(int i) {
  return i >= NUM_ALL_BUTTONS ? true : (pinFreeForButton(ALL_BUTTONS[i]) && buttonsFree(i + 1));
}
static_assert(buttonsDistinct(0, 1), "Hai nut trung chan");
// ENA phai la chan PWM KHONG thuoc Timer5 (Timer5 dung cho encoder)
static_assert(!(DRV_ENA1 >= 44 && DRV_ENA1 <= 46) && !(DRV_ENA2 >= 44 && DRV_ENA2 <= 46),
              "ENA khong duoc dung D44..D46 (Timer5 dang lay mau encoder)");
static_assert(!BUTTONS_ENABLED || buttonsFree(0),
              "Nut hoc mau trung chan dang dung");

// Kiem tra luc bien dich: chan line / driver / encoder khong trung nhau
constexpr uint8_t USED_PINS[] = {
  A0, A1, A2, A3, A4, A5, A6, A7,
  A8, A9, A10, A11, A12, A13, A14, A15,
  20, 21,                                       // I2C cam bien khoang cach
  SERVO_PIN,
  11, 12, 10, 9, 8, 6, 3, 2,                    // Sieu am trig / echo
  R1_PIN_VALID, R1_PIN_HOLD, R1_PIN_PLACED,     // Tin tu R1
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
