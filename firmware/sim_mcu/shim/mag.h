#ifndef SIM_MCU_MAG_H
#define SIM_MCU_MAG_H

#include <sensor_msgs/msg/magnetic_field.h>

class FakeMAG
{
public:
    bool init() { return true; }
    sensor_msgs__msg__MagneticField getData()
    {
        sensor_msgs__msg__MagneticField m{};
        return m;
    }
};

#ifndef USE_FAKE_MAG
#define USE_FAKE_MAG
#endif
#undef MAG
#define MAG FakeMAG

#endif
