#ifndef SIM_MCU_WIRE_H
#define SIM_MCU_WIRE_H
#include <cstdint>
#include <cstddef>
class TwoWire
{
public:
    void begin() {}
    void begin(int, int) {}
    void setClock(uint32_t) {}
    void beginTransmission(uint8_t) {}
    size_t write(uint8_t) { return 1; }
    uint8_t endTransmission(bool = true) { return 2; }
    uint8_t requestFrom(uint8_t, uint8_t) { return 0; }
    int available() { return 0; }
    int read() { return -1; }
};
extern TwoWire Wire;
#endif
