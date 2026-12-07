#include "Matrix.h"
#include <SPI.h>

namespace Matrix {

namespace {
  constexpr uint16_t TICK_HZ = Config::MATRIX_ROWS * Config::MATRIX_SUBSTEPS *
                               Config::MATRIX_REFRESH_HZ;
  constexpr uint16_t TIMER_COMPARE = (F_CPU / 64UL / TICK_HZ) - 1;   // prescaler 64

  volatile uint8_t frameBuffer[Config::MATRIX_ROWS];                 // shared with ISR
  volatile uint8_t litSubsteps = Config::MATRIX_SUBSTEPS;

  void sendTwoBytes(uint8_t first, uint8_t second) {
    digitalWrite(Pin::MATRIX_LATCH, LOW);
    SPI.transfer(first);
    SPI.transfer(second);
    digitalWrite(Pin::MATRIX_LATCH, HIGH);
  }

  void writeRow(uint8_t row, uint8_t columnBits) {
#if MATRIX_DRIVER == MATRIX_DRIVER_MAX7219
    sendTwoBytes(row + 1, columnBits);          // register DIG0..DIG7 = 1..8
#else
    // 74HC595 chain: first byte lands in the far register U2 (selects one
    // matrix column = cathode, active LOW), second byte in the near
    // register U1 (row anodes, active HIGH). Qn of each chip = bit n.
    sendTwoBytes(static_cast<uint8_t>(~(1U << row)), columnBits);
#endif
  }

  void clearAll() {
    for (uint8_t r = 0; r < Config::MATRIX_ROWS; r++) writeRow(r, 0);
  }

#if MATRIX_DRIVER == MATRIX_DRIVER_MAX7219
  void initMax7219() {
    sendTwoBytes(0x09, 0x00);   // no BCD decode
    sendTwoBytes(0x0A, 0x08);   // medium intensity
    sendTwoBytes(0x0B, 0x07);   // scan all 8 rows
    sendTwoBytes(0x0F, 0x00);   // display test off
    sendTwoBytes(0x0C, 0x01);   // normal operation
  }
#endif

  // Called by the Timer1 ISR: one sub-step of one row.
  void onTimerTick() {
    static uint8_t row = 0;
    static uint8_t subStep = 0;

    if (subStep == 0) {
      writeRow(row, frameBuffer[row]);
    } else if (subStep == litSubsteps) {
      writeRow(row, 0);                         // blank rest of the slot = dimming
    }
    if (++subStep >= Config::MATRIX_SUBSTEPS) {
      subStep = 0;
      row = (row + 1) % Config::MATRIX_ROWS;
    }
  }
}  // namespace

void begin() {
  pinMode(Pin::MATRIX_LATCH, OUTPUT);
  digitalWrite(Pin::MATRIX_LATCH, HIGH);
  SPI.begin();
  SPI.beginTransaction(SPISettings(4000000, MSBFIRST, SPI_MODE0));
#if MATRIX_DRIVER == MATRIX_DRIVER_MAX7219
  initMax7219();
#endif
  clearAll();

#if MATRIX_DRIVER == MATRIX_DRIVER_74HC595
  // Only the raw 74HC595 matrix needs software row scanning.
  // The MAX7219 scans its 8 rows by itself.
  noInterrupts();
  TCCR1A = 0;
  TCCR1B = _BV(WGM12) | _BV(CS11) | _BV(CS10);   // CTC, prescaler 64
  OCR1A  = TIMER_COMPARE;
  TCNT1  = 0;
  TIMSK1 = _BV(OCIE1A);
  interrupts();
#endif
}

void show(const Frame& frame, uint8_t brightnessSubsteps) {
#if MATRIX_DRIVER == MATRIX_DRIVER_MAX7219
  // MAX7219 keeps the picture in its own registers: write only on change,
  // brightness through the intensity register (0x00..0x0F).
  static Frame   lastFrame = {};
  static uint8_t lastBrightness = 0xFF;
  if (brightnessSubsteps == lastBrightness &&
      memcmp(&lastFrame, &frame, sizeof(Frame)) == 0) return;
  lastFrame = frame;
  lastBrightness = brightnessSubsteps;
  for (uint8_t r = 0; r < Config::MATRIX_ROWS; r++) writeRow(r, frame.row[r]);
  const uint8_t intensity = (brightnessSubsteps >= Config::MATRIX_SUBSTEPS) ? 0x0F : 0x03;
  sendTwoBytes(0x0A, intensity);
#else
  // Freenove 8x8 matrix: rows are anodes (fed HIGH by the near 595 through
  // 1k resistors), columns are cathodes (pulled LOW one at a time by the far
  // 595). The ISR therefore scans COLUMNS: transpose the picture so that
  // scanBuffer[c] bit r = LED at row r, column c (column 0 = left = MSB).
  uint8_t scanBuffer[Config::MATRIX_ROWS];
  for (uint8_t c = 0; c < Config::MATRIX_ROWS; c++) {
    uint8_t rowsOn = 0;
    for (uint8_t r = 0; r < Config::MATRIX_ROWS; r++) {
      if (frame.row[r] & (0x80 >> c)) rowsOn |= static_cast<uint8_t>(1U << r);
    }
    scanBuffer[c] = rowsOn;
  }
  noInterrupts();
  for (uint8_t c = 0; c < Config::MATRIX_ROWS; c++) frameBuffer[c] = scanBuffer[c];
  litSubsteps = brightnessSubsteps;
  interrupts();
#endif
}

}  // namespace Matrix

#if MATRIX_DRIVER == MATRIX_DRIVER_74HC595
ISR(TIMER1_COMPA_vect) {
  Matrix::onTimerTick();
}
#endif
