#pragma once
// Encoder trai (C1=D28, C2=D22) va phai (C1=D26, C2=D24).
// D22/24/26/28 (PORTA) khong co ngat ngoai / pin-change -> doc A/B bang polling
// trong ISR(TIMER5_COMPA_vect) 20 kHz, giai ma quadrature bang bang tra.
#include <Arduino.h>

// Ban sao trang thai encoder, chup nguyen tu (trong vung noInterrupts)
struct EncSnap {
  long count;
  unsigned long edgesA, edgesB, invalid;
  uint8_t state;
};

void    encoderInit();      // Cau hinh chan encoder (INPUT_PULLUP) roi bat Timer5 lay mau
EncSnap encSnapL();         // Doc nguyen tu encoder TRAI
EncSnap encSnapR();         // Doc nguyen tu encoder PHAI
void    encZeroBoth();      // Lenh Z: dua bo dem trai/phai ve 0
void    printEncoders();    // Lenh E

// Theo doi encoder khi quay banh bang tay (lenh W). Nguoi goi phai dung dong co truoc.
void encoderWatchStart();
void encoderWatchStop(const __FlashStringHelper *reason);   // Ket thuc neu dang theo doi
void encoderWatchUpdate(unsigned long now);
