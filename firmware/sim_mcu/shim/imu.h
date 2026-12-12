#ifndef SIM_MCU_IMU_H
#define SIM_MCU_IMU_H

#include "imu_interface.h"

class FakeIMU : public IMUInterface
{
public:
    bool startSensor() override { return true; }

    geometry_msgs__msg__Vector3 readAccelerometer() override
    {
        geometry_msgs__msg__Vector3 a{};
        a.x = 0.0;
        a.y = 0.0;
        a.z = g_to_accel_;
        return a;
    }

    geometry_msgs__msg__Vector3 readGyroscope() override
    {
        geometry_msgs__msg__Vector3 g{};
        return g;
    }
};

#ifndef USE_FAKE_IMU
#define USE_FAKE_IMU
#endif
#undef IMU
#define IMU FakeIMU

#endif
