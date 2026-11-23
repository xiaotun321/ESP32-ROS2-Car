#pragma once
#include <algorithm>
#include <cmath>
#include <stdint.h>
#include <stddef.h>
using std::isfinite;
#define ARDUINO_USB_CDC_ON_BOOT 1
#define IRAM_ATTR
#define DRAM_ATTR
#define HIGH 1
#define LOW 0
#define OUTPUT 1
#define INPUT_PULLUP 2
#define CHANGE 3
#define portMUX_INITIALIZER_UNLOCKED 0
using portMUX_TYPE = int;
inline void portENTER_CRITICAL_ISR(int *) {}
inline void portEXIT_CRITICAL_ISR(int *) {}
inline void portENTER_CRITICAL(int *) {}
inline void portEXIT_CRITICAL(int *) {}
extern uint32_t testNow;
extern int pinValues[50];
inline uint32_t millis() { return testNow; }
inline void delay(unsigned n) { testNow += n; }
template<class T> T constrain(T v, T lo, T hi) { return std::max(lo, std::min(v, hi)); }
inline void digitalWrite(int pin, int value) { pinValues[pin] = value; }
inline int digitalRead(int pin) { return pinValues[pin]; }
inline void pinMode(int, int) {}
inline void ledcWrite(int, int) {}
inline void ledcSetup(int, unsigned, int) {}
inline void ledcAttachPin(int, int) {}
inline void attachInterruptArg(int, void (*)(void *), void *, int) {}
struct Console {
    void begin(int) {}
    int available() { return 0; }
    int read() { return -1; }
    void println(const char * = "") {}
    template<class... T> void printf(const char *, T...) {}
};
extern Console Serial0;
