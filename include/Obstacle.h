#pragma once
// Cam bien khoang cach laser VL53L1X / VL53L0X (I2C 0x29). Mega: SDA = D20, SCL = D21, VIN -> 5V, GND -> GND.
// GPIO1, XSHUT de trong. Tu nhan loai chip luc khoi dong. Doc khong chan (continuous mode).
#include <Arduino.h>

void obstInit();                      // Sau Serial.begin()
void obstUpdate(unsigned long now);   // Goi moi vong loop()
bool obstPresent();                   // Cam bien tra loi va khoi tao OK?
int  obstDistanceMm();                // Lan do hop le gan nhat (mm), -1 neu khong co / ngoai tam
bool obstNear();                      // >= OBST_CONFIRM lan do lien tiep < LF_OBST_STOP_MM
void obstPrint();                     // Lenh O
