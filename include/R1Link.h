#pragma once
// Tin tu R1 (Lot Handler) qua ESP32-S3 tren R2 (ESP-NOW), 3 chan muc 3.3 V, mac dinh 1, kich = 0:
//   GPIO4 -> R1_PIN_VALID : 0 = co tin tu R1, 1 = mat song (khi do BO QUA 2 chan con lai)
//   GPIO5 -> R1_PIN_HOLD  : 0 = R1 dang cam WIP
//   GPIO6 -> R1_PIN_PLACED: DOI MUC moi lan R1 dat xong 1 WIP (khong nhin muc 0/1)
// Doc INPUT (KHONG keo len 5 V: chan ESP32 chi chiu 3.3 V), loc nhieu R1_DEBOUNCE lan doc lien tiep.
#include <Arduino.h>

void r1Init();
void r1Update(unsigned long now);   // Goi moi vong loop()
bool r1Valid();                     // Co tin tu R1 (GPIO4 = 0, da loc)
bool r1Holding();                   // R1 dang cam WIP (chi co nghia khi r1Valid())
uint8_t r1PlacedLevel();            // Muc GPIO6 da loc (so sanh voi lan truoc de biet "da dat")
void r1Print();                     // Lenh Y
