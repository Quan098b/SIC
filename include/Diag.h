#pragma once
#include <Arduino.h>

// Chan doan "treo": ly do khoi dong lai (sut ap / reset / watchdog), RAM trong it nhat tung co,
// vong loop lau nhat. diagInit() goi DAU setup (sau Serial.begin), diagLoop() moi vong loop, diagPrint() lenh M.
void diagInit();
void diagLoop();
void diagPrint();
