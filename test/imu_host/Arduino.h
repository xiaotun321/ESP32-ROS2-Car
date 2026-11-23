#pragma once
#include <stddef.h>
#include <stdint.h>
struct Console {
    void println(const char *) {}
    template <typename... Args> void printf(const char *, Args...) {}
};
extern Console Serial0;
inline void delay(unsigned) {}
extern uint32_t testMillis;
inline uint32_t millis() { return testMillis; }
