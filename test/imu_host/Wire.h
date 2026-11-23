#pragma once
#include <array>
#include <cassert>
#include <stddef.h>
#include <stdint.h>
#include <vector>
namespace fake {
extern std::array<uint8_t, 256> registers;
extern uint8_t device;
extern bool online, shortRead, beginOk;
extern int failRegister;
}
class TwoWire {
    uint8_t address = 0, reg = 0;
    std::vector<uint8_t> tx;
public:
    explicit TwoWire(int) {}
    bool begin(int sda, int scl, uint32_t frequency) {
        assert(sda == 10 && scl == 11 && frequency == 400000);
        return fake::beginOk;
    }
    void setTimeOut(unsigned timeout) { assert(timeout == 10); }
    void beginTransmission(uint8_t addr) { address = addr; tx.clear(); }
    size_t write(uint8_t data) { tx.push_back(data); return 1; }
    uint8_t endTransmission(bool) {
        if (!fake::online || address != fake::device) return 2;
        assert(!tx.empty());
        reg = tx[0];
        if (reg == fake::failRegister) return 4;
        if (tx.size() == 2) fake::registers[reg] = tx[1];
        return 0;
    }
    size_t requestFrom(uint8_t, size_t size, bool) {
        return fake::shortRead ? size - 1 : size;
    }
    int read() { return fake::registers[reg++]; }
};
