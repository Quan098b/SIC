#pragma once
// Cam bien line: 2 thanh x 8 mat analog qua CD74HC4067 (S0..S3 = D2..D5, SIG = A0).
// LINE TRUOC / LINE SAU: kenh bat dau FRONT_BASE_CH / REAR_BASE_CH trong config.h.
#include <Arduino.h>

void lineInit();                     // Cau hinh S0..S3 / SIG, chon kenh 0, xoa MIN/MAX
void lineUpdate(unsigned long now);  // Neu dang bat in: quet 16 kenh, in moi REPORT_MS
bool lineTogglePrint();              // Lenh P: bat/tat in, tra ve trang thai moi
bool lineToggleRange();              // Lenh D: bat/tat bang MIN/MAX/DELTA, tra ve trang thai moi
void lineResetRange();               // Lenh X: xoa MIN/MAX
bool linePrintEnabled();             // Dung cho bang huong dan (H)

// Doc 8 mat cua 1 thanh (front = LINE TRUOC, nguoc lai LINE SAU) vao out[0..7].
// Dung cung ham doc ADC voi che do in; khong in, khong doi MIN/MAX; chay ca khi in line dang tat.
void lineReadBar(bool front, int out[]);
