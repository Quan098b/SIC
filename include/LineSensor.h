#pragma once
// Cam bien line: 2 thanh x 8 mat analog qua CD74HC4067 (S0..S3 = D2..D5, SIG = A0).
// LINE TRUOC = C8..C15, LINE SAU = C0..C7 (da xac minh tren robot).
#include <Arduino.h>

void lineInit();                     // Cau hinh S0..S3 / SIG, chon kenh 0, xoa MIN/MAX
void lineUpdate(unsigned long now);  // Neu dang bat in: quet 16 kenh, in moi REPORT_MS
bool lineTogglePrint();              // Lenh P: bat/tat in, tra ve trang thai moi
bool lineToggleRange();              // Lenh D: bat/tat bang MIN/MAX/DELTA, tra ve trang thai moi
void lineResetRange();               // Lenh X: xoa MIN/MAX
bool linePrintEnabled();             // Dung cho bang huong dan (H)
