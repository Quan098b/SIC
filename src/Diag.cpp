#include "Diag.h"
#include <avr/wdt.h>
#include "LineFollow.h"

// Giu qua reset (khong qua mat nguon): dang chay bam line luc bi khoi dong lai?
static const uint16_t DIAG_MAGIC = 0x5A3C;
uint16_t diagMagic __attribute__((section(".noinit")));
uint8_t diagWasRunning __attribute__((section(".noinit")));
uint16_t diagResetsWhileRunning __attribute__((section(".noinit")));
static bool bootWasRunning = false;

// ---------------- Ly do khoi dong lai ----------------
// Doc MCUSR truoc khi code Arduino chay (.init3), luu vao .noinit (khong bi xoa khi khoi dong).
uint8_t diagMcusr __attribute__((section(".noinit")));
void diagGetMcusr() __attribute__((naked, used, section(".init3")));
void diagGetMcusr() {
  diagMcusr = MCUSR;
  MCUSR = 0;
  wdt_disable();
}

// ---------------- RAM trong it nhat (to vung stack bang mau, dem phan chua bi dung) ----------------
extern char __heap_start;
extern char *__brkval;
static const uint8_t PAINT = 0xC5;

static char *heapEnd() { return __brkval ? __brkval : &__heap_start; }

static void paintStack() {
  char here;
  char *p = heapEnd();
  char *stop = &here - 64;                            // Chua lai stack dang dung
  while (p < stop) *p++ = PAINT;
}

static unsigned minFreeRam() {                        // Byte chua tung bi stack / heap cham toi
  char *p = heapEnd();
  unsigned n = 0;
  while (*(uint8_t *)p == PAINT && n < 8192) { p++; n++; }
  return n;
}

static unsigned freeRamNow() {
  char here;
  return (unsigned)(&here - heapEnd());
}

// ---------------- Vong loop lau nhat ----------------
static unsigned long loopPrevUs = 0, loopMaxUs = 0, loopCount = 0;

static void printResetCause() {
  Serial.print(F("[RESET] Ly do khoi dong:"));
  uint8_t r = diagMcusr;
  if (r & _BV(PORF))  Serial.print(F(" BAT NGUON"));
  if (r & _BV(EXTRF)) Serial.print(F(" NUT RESET / mo Serial / nap code"));
  if (r & _BV(BORF))  Serial.print(F(" !!! SUT AP (brown-out) - nguon tut khi dong co keo manh"));
  if (r & _BV(WDRF))  Serial.print(F(" !!! WATCHDOG"));
  if (r == 0)         Serial.print(F(" khong ro (bootloader da xoa co)"));
  Serial.println();
  if (bootWasRunning) {
    Serial.println(F("[RESET] !!! Mega KHOI DONG LAI TRONG LUC DANG CHAY (khong phai bat nguon). Neu khong ai mo"));
    Serial.println(F("[RESET]     Serial / bam reset -> SUT AP nguon (dong co keo manh / phanh) hoac nhieu."));
  }
  Serial.print(F("[RESET] So lan khoi dong lai luc dang chay (tu luc bat nguon): "));
  Serial.println(diagResetsWhileRunning);
}

void diagInit() {
  paintStack();
  if (diagMagic != DIAG_MAGIC) {                      // Vua bat nguon: RAM ngau nhien -> khoi tao
    diagMagic = DIAG_MAGIC;
    diagResetsWhileRunning = 0;
    diagWasRunning = 0;
  }
  bootWasRunning = diagWasRunning;
  if (bootWasRunning) diagResetsWhileRunning++;
  diagWasRunning = 0;
  printResetCause();
}

void diagLoop() {
  unsigned long t = micros();
  if (loopPrevUs) {
    unsigned long d = t - loopPrevUs;
    if (d > loopMaxUs) loopMaxUs = d;
  }
  loopPrevUs = t;
  loopCount++;
  diagWasRunning = lfRunning() ? 1 : 0;
}

void diagPrint() {
  printResetCause();
  Serial.print(F("[RAM] trong hien tai "));
  Serial.print(freeRamNow());
  Serial.print(F(" byte | trong IT NHAT tung co "));
  Serial.print(minFreeRam());
  Serial.print(F(" byte (tong 8192; < 300 la nguy hiem)"));
  Serial.println();
  Serial.print(F("[LOOP] vong lau nhat "));
  Serial.print(loopMaxUs / 1000.0f, 1);
  Serial.print(F(" ms | so vong "));
  Serial.print(loopCount);
  Serial.print(F(" | chay duoc "));
  Serial.print(millis() / 1000);
  Serial.println(F(" s tu luc khoi dong"));
  loopMaxUs = 0;                                      // Do lai tu lan xem nay
}
