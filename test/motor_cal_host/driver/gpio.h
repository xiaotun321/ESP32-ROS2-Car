#pragma once
using gpio_num_t = int;
inline int gpio_get_level(gpio_num_t pin) { return digitalRead(pin); }
