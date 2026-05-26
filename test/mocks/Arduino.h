#ifndef MOCK_ARDUINO_H
#define MOCK_ARDUINO_H

// This header is force-included (via -include) into every compilation unit.
// Guard with __cplusplus so it does not pollute Unity's own C sources.
#ifdef __cplusplus

#include <stdint.h>
#include <stddef.h>
#include <stdlib.h>

typedef uint8_t byte;
typedef bool boolean;

#define HIGH 0x1
#define LOW 0x0
#define INPUT 0x0
#define OUTPUT 0x1
#define INPUT_PULLUP 0x2

// --- Mock state globals (defined in each test file) ---
extern int mock_lastPinMode_pin;
extern int mock_lastPinMode_mode;
extern int mock_lastDigitalWrite_pin;
extern int mock_lastDigitalWrite_val;
extern int mock_lastDigitalRead_pin;
extern int mock_digitalRead_return;
extern unsigned long mock_millis_return;

static inline void pinMode(uint8_t pin, uint8_t mode) {
  mock_lastPinMode_pin = pin;
  mock_lastPinMode_mode = mode;
}

static inline void digitalWrite(uint8_t pin, uint8_t val) {
  mock_lastDigitalWrite_pin = pin;
  mock_lastDigitalWrite_val = val;
}

static inline int digitalRead(uint8_t pin) {
  mock_lastDigitalRead_pin = pin;
  return mock_digitalRead_return;
}

// Auto-increments so time-bounded while-loops eventually exit.
static inline unsigned long millis() {
  return mock_millis_return++;
}

// --- Serial stub (one copy per TU, all no-ops) ---
class SerialClass {
public:
  void begin(unsigned long) {}
  void print(const char *) {}
  void print(int) {}
  void println(const char *) {}
  void println(int) {}
  void println() {}
  int available() { return 0; }
  int read() { return -1; }
};

static SerialClass Serial;

#endif // __cplusplus
#endif // MOCK_ARDUINO_H
