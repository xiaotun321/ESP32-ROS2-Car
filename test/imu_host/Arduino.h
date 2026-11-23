#pragma once
#include <stddef.h>
#include <stdint.h>
struct Console {
    template <typename... Args> void printf(const char *, Args...) {}
};
extern Console Serial0;
inline void delay(unsigned) {}
