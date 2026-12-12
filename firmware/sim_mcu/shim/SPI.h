#ifndef SIM_MCU_SPI_H
#define SIM_MCU_SPI_H
#include <cstdint>
class SPIClass
{
public:
    void begin() {}
    uint8_t transfer(uint8_t) { return 0; }
};
extern SPIClass SPI;
#endif
