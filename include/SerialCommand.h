#pragma once
// Nhan lenh Serial (115200) va dieu phoi dung an toan cho moi module.
#include <Arduino.h>

void serialCommandPoll();   // Doc het ky tu dang cho; 'S'/'s' dung ngay, lenh khac thuc thi khi gap CR/LF
void printHelp();           // Lenh H (cung in luc khoi dong)

// Dung moi thu: dong co, thu chan, theo doi encoder, hieu chuan K, dong bo T, bao cao lan chay L/R/B.
// quiet = true: khong in dong ">> DUNG" khi khong co lan chay L/R/B nao dang dien ra.
void stopAll(const __FlashStringHelper *reason, bool quiet);
