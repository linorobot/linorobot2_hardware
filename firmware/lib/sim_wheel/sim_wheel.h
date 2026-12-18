// Copyright (c) 2021 Juan Miguel Jimeno
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef SIM_WHEEL_H
#define SIM_WHEEL_H

#include <Arduino.h>
#include <math.h>
#include "config.h"
#include "motor_interface.h"

// First-order simulated wheel + quadrature encoder pair for bench testing
// without physical motors or encoders (both on bare MCUs with -DUSE_SIM_WHEELS
// and on the Linux host sim_mcu target).
class SimWheelState
{
public:
    float rpm = 0.0f;
    float target_rpm = 0.0f;
    double ticks = 0.0;
    int counts_per_rev = 450;
    unsigned long last_us = 0;

    void setPWM(int pwm, int pwm_max)
    {
        if (pwm_max <= 0) pwm_max = 1023;
        float duty = (float)pwm / (float)pwm_max;
        if (duty > 1.0f) duty = 1.0f;
        if (duty < -1.0f) duty = -1.0f;
        float max_rpm = (float)MOTOR_MAX_RPM;
        target_rpm = duty * max_rpm;
    }

    void step()
    {
        unsigned long now = micros();
        if (last_us == 0)
        {
            last_us = now;
            return;
        }
        float dt = (float)(now - last_us) * 1e-6f;
        last_us = now;
        if (dt <= 0.0f || dt > 1.0f) return;

        // First-order lag (tau = 80 ms) matching a small DC gearmotor.
        const float tau = 0.08f;
        float alpha = 1.0f - expf(-dt / tau);
        rpm += alpha * (target_rpm - rpm);
        if (fabsf(rpm) < 0.05f && fabsf(target_rpm) < 0.05f)
        {
            rpm = 0.0f;
        }
        ticks += (double)rpm * ((double)counts_per_rev / 60.0) * (double)dt;
    }
};

inline SimWheelState &simWheelSlot(int idx)
{
    static SimWheelState slots[4];
    if (idx < 0) idx = 0;
    if (idx > 3) idx = 3;
    return slots[idx];
}

inline int nextSimMotorSlot()
{
    static int next_idx = 0;
    return next_idx++ & 3;
}

inline int nextSimEncoderSlot()
{
    static int next_idx = 0;
    return next_idx++ & 3;
}

class SimMotor : public MotorInterface
{
private:
    int slot_;
    int pwm_max_;

protected:
    void forward(int pwm) override
    {
        simWheelSlot(slot_).setPWM(abs(pwm), pwm_max_);
    }

    void reverse(int pwm) override
    {
        simWheelSlot(slot_).setPWM(-abs(pwm), pwm_max_);
    }

public:
    SimMotor(float /*pwm_frequency*/, int pwm_bits, bool invert,
             int /*pwm_pin*/, int /*in_a_pin*/, int /*in_b_pin*/)
        : MotorInterface(invert),
          slot_(nextSimMotorSlot()),
          pwm_max_((1 << pwm_bits) - 1)
    {
    }

    void begin() override
    {
        simWheelSlot(slot_).setPWM(0, pwm_max_);
    }

    void brake() override
    {
        simWheelSlot(slot_).setPWM(0, pwm_max_);
    }
};

class SimEncoder
{
private:
    int slot_;
    int counts_per_rev_;
    bool invert_;

public:
    SimEncoder(int /*pin1*/, int /*pin2*/, int counts_per_rev, bool invert = false)
        : slot_(nextSimEncoderSlot()),
          counts_per_rev_(counts_per_rev > 0 ? counts_per_rev : 450),
          invert_(invert)
    {
        simWheelSlot(slot_).counts_per_rev = counts_per_rev_;
    }

    float getRPM()
    {
        SimWheelState &w = simWheelSlot(slot_);
        w.step();
        return invert_ ? -w.rpm : w.rpm;
    }

    inline int32_t read()
    {
        SimWheelState &w = simWheelSlot(slot_);
        w.step();
        int32_t t = (int32_t)w.ticks;
        return invert_ ? -t : t;
    }

    inline void write(int32_t p)
    {
        simWheelSlot(slot_).ticks = (double)(invert_ ? -p : p);
    }
};

#endif
