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

#ifndef DEFAULT_IMU
#define DEFAULT_IMU

//include IMU base interface
#include "imu_interface.h"

//include sensor API headers
#include "I2Cdev.h"
#include "ADXL345.h"
#include "ITG3200.h"
#include "HMC5883L.h"
#include "MPU6050.h"
#include "MPU9250.h"
#include "QMI8658.h"

#include "syslog.h"

class GY85IMU: public IMUInterface 
{
    private:
        //constants specific to the sensor
        const float accel_scale_ = 1 / 256.0;
        const float gyro_scale_ = 1 / 14.375;

        // driver objects to be used
        ADXL345 accelerometer_;
        ITG3200 gyroscope_;

        // returned vector for sensor reading
        geometry_msgs__msg__Vector3 accel_;
        geometry_msgs__msg__Vector3 gyro_;

    public:
        GY85IMU()
        {
            // accel_cov_ = 0.001; //you can overwrite the convariance values here
            // gyro_cov_ = 0.001; //you can overwrite the convariance values here
        }

        bool startSensor() override
        {
            // here you can override startSensor() function and use the sensor's driver API
            // to initialize and test the sensor's connection during boot time
            Wire.begin();
            bool ret;
            accelerometer_.initialize();
            ret = accelerometer_.testConnection();
            if(!ret)
                return false;

            gyroscope_.initialize();
            ret = gyroscope_.testConnection();
            if(!ret)
                return false;

            return true;
        }

        geometry_msgs__msg__Vector3 readAccelerometer() override
        {
            // here you can override readAccelerometer function and use the sensor's driver API
            // to grab the data from accelerometer and return as a Vector3 object
            int16_t ax, ay, az;
            
            accelerometer_.getAcceleration(&ax, &ay, &az);

            accel_.x = ax * (double) accel_scale_ * g_to_accel_;
            accel_.y = ay * (double) accel_scale_ * g_to_accel_;
            accel_.z = az * (double) accel_scale_ * g_to_accel_;

            return accel_;
        }

        geometry_msgs__msg__Vector3 readGyroscope() override
        {
            // here you can override readAccelerometer function and use the sensor's driver API
            // to grab the data from gyroscope and return as a Vector3 object
            int16_t gx, gy, gz;

            gyroscope_.getRotation(&gx, &gy, &gz);

            gyro_.x = gx * (double) gyro_scale_ * DEG_TO_RAD;
            gyro_.y = gy * (double) gyro_scale_ * DEG_TO_RAD;
            gyro_.z = gz * (double) gyro_scale_ * DEG_TO_RAD;

            return gyro_;
        }
};


class MPU6050IMU: public IMUInterface 
{
    private:
        const float accel_scale_ = 1 / 16384.0;
        const float gyro_scale_ = 1 / 131.0;

        MPU6050 accelgyro_;

        geometry_msgs__msg__Vector3 accel_;
        geometry_msgs__msg__Vector3 gyro_;

    public:
        MPU6050IMU()
        {
        }

        bool startSensor() override
        {
            Wire.begin();
            bool ret;
            accelgyro_.initialize();
            ret = accelgyro_.testConnection();
            if(!ret)
                return false;

            accelgyro_.CalibrateAccel();
            accelgyro_.CalibrateGyro();
            return true;
        }

        geometry_msgs__msg__Vector3 readAccelerometer() override
        {
            int16_t ax, ay, az;
            
            accelgyro_.getAcceleration(&ax, &ay, &az);

            accel_.x = ax * (double) accel_scale_ * g_to_accel_;
            accel_.y = ay * (double) accel_scale_ * g_to_accel_;
            accel_.z = az * (double) accel_scale_ * g_to_accel_;

            return accel_;
        }

        geometry_msgs__msg__Vector3 readGyroscope() override
        {
            int16_t gx, gy, gz;

            accelgyro_.getRotation(&gx, &gy, &gz);

            gyro_.x = gx * (double) gyro_scale_ * DEG_TO_RAD;
            gyro_.y = gy * (double) gyro_scale_ * DEG_TO_RAD;
            gyro_.z = gz * (double) gyro_scale_ * DEG_TO_RAD;

            return gyro_;
        }
};

class MPU9250IMU: public IMUInterface 
{
    private:
        const float accel_scale_ = 1 / 16384.0;
        const float gyro_scale_ = 1 / 131.0;

        MPU9250 accelgyro_;

        geometry_msgs__msg__Vector3 accel_;
        geometry_msgs__msg__Vector3 gyro_;

    public:
        MPU9250IMU()
        {
        }

        bool startSensor() override
        {
            Wire.begin();
            bool ret;
            accelgyro_.initialize();
            ret = accelgyro_.testConnection();
            if(!ret)
                return false;

            return true;
        }

        geometry_msgs__msg__Vector3 readAccelerometer() override
        {
            int16_t ax, ay, az;
            
            accelgyro_.getAcceleration(&ax, &ay, &az);

            accel_.x = ax * (double) accel_scale_ * g_to_accel_;
            accel_.y = ay * (double) accel_scale_ * g_to_accel_;
            accel_.z = az * (double) accel_scale_ * g_to_accel_;

            return accel_;
        }

        geometry_msgs__msg__Vector3 readGyroscope() override
        {
            int16_t gx, gy, gz;

            accelgyro_.getRotation(&gx, &gy, &gz);

            gyro_.x = gx * (double) gyro_scale_ * DEG_TO_RAD;
            gyro_.y = gy * (double) gyro_scale_ * DEG_TO_RAD;
            gyro_.z = gz * (double) gyro_scale_ * DEG_TO_RAD;

            return gyro_;
        }
};

class FakeIMU: public IMUInterface 
{
    private:
        geometry_msgs__msg__Vector3 accel_;
        geometry_msgs__msg__Vector3 gyro_;

    public:
        FakeIMU()
        {
        }

        bool startSensor() override
        {
            return true;
        }

        geometry_msgs__msg__Vector3 readAccelerometer() override
        {
            return accel_;
        }

        geometry_msgs__msg__Vector3 readGyroscope() override
        {
            return gyro_;
        }
};

class QMI8658IMU: public IMUInterface 
{
    private:
        QMI8658 qmi8658_;

        geometry_msgs__msg__Vector3 accel_;
        geometry_msgs__msg__Vector3 gyro_;

    public:
        QMI8658IMU()
        {
        }

        bool startSensor() override
        {
            Wire.begin();
	    if (qmi8658_.begin() == 0){
	        // Serial.println("qmi8658_init fail");
	        return false;
	    }
	    return true;
        }

        geometry_msgs__msg__Vector3 readAccelerometer() override
        {
	    float ac[3];
            qmi8658_.read_acc(ac);
            accel_.x = ac[0];
            accel_.y = ac[1];
            accel_.z = ac[2];
            return accel_;
        }

        geometry_msgs__msg__Vector3 readGyroscope() override
        {
	    float gy[3];
            qmi8658_.read_gyro(gy);
            gyro_.x = gy[0];
            gyro_.y = gy[1];
            gyro_.z = gy[2];
            return gyro_;
        }
};

// Note: Sparkfun library redefines I2C_BUFFER_LENGTH, so we undefine it for this class
#ifdef I2C_BUFFER_LENGTH
#undef I2C_BUFFER_LENGTH
#endif
#include <SparkFun_BNO080_Arduino_Library.h>

#ifndef BNO085_I2C_ADDR
#define BNO085_I2C_ADDR BNO080_DEFAULT_ADDRESS
#endif

class BNO085IMU: public IMUInterface 
{
    private:
        BNO080 bno085_;
        const int bno085UpdateRateMs = 20;   // 50Hz update rate (standard for ROS IMU messages)
        const float accel_cov_ = 0.01;
        const float gyro_cov_ = 0.001;
        const float ori_xy_cov_ = 0.01;
        const float ori_z_cov_ = 0.05;

        unsigned long nextUpdateTime = 0;

        geometry_msgs__msg__Vector3 accel_;
        geometry_msgs__msg__Vector3 gyro_;

        // State Machine Enumeration
        enum IMUState {
        STATE_DISCONNECTED,
        STATE_SEND_CONFIG,
        STATE_CHECK_RESET,
        STATE_VALIDATE_STREAM,
        STATE_RUNNING
        };

        // Global State Variables for the IMU State Machine
        IMUState imuState = STATE_DISCONNECTED;
        unsigned long stateTimer = 0;
        int validPacketCount = 0;
        int configAttempts = 0;

    public:
        BNO085IMU()
        {
        }

        bool startSensor() override
        {
            Wire.begin();
            if (bno085_.begin(BNO085_I2C_ADDR) == 0){
                // Serial.println("bno085_init fail");
                syslog(LOG_ERR, "%s BNO085 IMU init fail %lu", __FUNCTION__, millis());
                imuState = STATE_DISCONNECTED;
                return false;
            }
            syslog(LOG_INFO, "%s BNO085 IMU init success %lu", __FUNCTION__, millis());
            imuState = STATE_SEND_CONFIG;

            return true;
        }

        geometry_msgs__msg__Vector3 readAccelerometer() override
        {
            accel_.x = bno085_.getAccelX();
            accel_.y = bno085_.getAccelY();
            accel_.z = bno085_.getAccelZ();
            return accel_;
        }

        geometry_msgs__msg__Vector3 readGyroscope() override
        {
            // The SparkFun BNO080 library already returns calibrated gyro in rad/s
            // (SH-2 gyro report, Q point 9), so no DEG_TO_RAD conversion here.
            gyro_.x = bno085_.getGyroX();
            gyro_.y = bno085_.getGyroY();
            gyro_.z = bno085_.getGyroZ();
            return gyro_;
        }

        sensor_msgs__msg__Imu getData()
        {
            if (!runIMUStateMachine()) {
                logImuDataUnavailable();
                return imu_msg_;
            }
            // No deadband: the BNO085 runs its own dynamic gyro bias calibration, and
            // forcing small rates to exactly 0 tells the EKF "not rotating" with high confidence.
            imu_msg_.angular_velocity = readGyroscope();

            imu_msg_.angular_velocity_covariance[0] = gyro_cov_;
            imu_msg_.angular_velocity_covariance[4] = gyro_cov_;
            imu_msg_.angular_velocity_covariance[8] = gyro_cov_;

            imu_msg_.linear_acceleration = readAccelerometer();
            imu_msg_.linear_acceleration_covariance[0] = accel_cov_;
            imu_msg_.linear_acceleration_covariance[4] = accel_cov_;
            imu_msg_.linear_acceleration_covariance[8] = accel_cov_;

            imu_msg_.orientation.x = bno085_.getQuatI();
            imu_msg_.orientation.y = bno085_.getQuatJ();
            imu_msg_.orientation.z = bno085_.getQuatK();
            imu_msg_.orientation.w = bno085_.getQuatReal();

            imu_msg_.orientation_covariance[0] = ori_xy_cov_;
            imu_msg_.orientation_covariance[4] = ori_xy_cov_;
            imu_msg_.orientation_covariance[8] = ori_z_cov_;

            return imu_msg_;
        }

        // The BNO085 IMU has an I2C interface that doesn't work well with the ESP32.
        // To work around this, we implement a state machine to manage the IMU's initialization and data streaming.
        bool runIMUStateMachine()
        {
        switch (imuState) {

          case STATE_DISCONNECTED:
            if (millis() - stateTimer >= 500) {
                stateTimer = millis();
                if (bno085_.begin(BNO085_I2C_ADDR) == true) {
                syslog(LOG_INFO, "%s [I2C] Link achieved. Moving to configuration step.", __FUNCTION__);
                imuState = STATE_SEND_CONFIG;
                }
            }
            break;

          case STATE_SEND_CONFIG:
            configAttempts++;
            syslog(LOG_INFO, "%s [CONFIG] Transmitting 6-DOF Profile (Try # %d)...", __FUNCTION__, configAttempts);

            bno085_.hasReset(); // Clear historical reset tracking bits

            bno085_.enableGameRotationVector(bno085UpdateRateMs);
            bno085_.enableGyro(bno085UpdateRateMs);
            bno085_.enableAccelerometer(bno085UpdateRateMs);
            bno085_.endCalibration(); // Anchor our saved physical Tare profile

            stateTimer = millis();
            imuState = STATE_CHECK_RESET;
            break;

          case STATE_CHECK_RESET:
            if (millis() - stateTimer >= 400) {
                if (bno085_.hasReset()) {
                syslog(LOG_INFO, "%s [WARNING] Reset flag caught during parsing. Cyclical retry...", __FUNCTION__);
                imuState = STATE_SEND_CONFIG;
                } else {
                syslog(LOG_INFO, "%s [VALIDATION] Checking telemetry stream integrity...", __FUNCTION__);
                validPacketCount = 0;
                stateTimer = millis();
                imuState = STATE_VALIDATE_STREAM;
                }
            }
            break;

          case STATE_VALIDATE_STREAM:
            // Note: myIMU.dataAvailable() internally executes and evaluates getReadings()
            if (bno085_.dataAvailable() == true) {
                // 2. Verify the active packet type matches our navigation profile.
                // This isolates the actual 6-DOF frame and strips out 0.06 diagnostic responses.
                if (bno085_.getReadings() == SENSOR_REPORTID_GAME_ROTATION_VECTOR) {
                    float testYaw = bno085_.getYaw();
                    if (!isnan(testYaw)) {
                        validPacketCount++;
                    }
                }
            }

            if (validPacketCount >= 10) {
                syslog(LOG_INFO, "%s [SUCCESS] Navigation data streams verified numeric!", __FUNCTION__);
                imuState = STATE_RUNNING;
            }
            else if (millis() - stateTimer >= 1500) {
                syslog(LOG_INFO, "%s [TIMEOUT] Stream unpopulated or stuck on NaN. Soft resetting...", __FUNCTION__);
                bno085_.softReset();
                stateTimer = millis();
                imuState = STATE_CHECK_RESET;
            }
            break;

          case STATE_RUNNING:
            if (bno085_.dataAvailable() == true) {
                // Enforce the layout check in real-time execution to prevent background packets from causing spikes
                if (bno085_.getReadings() == SENSOR_REPORTID_GAME_ROTATION_VECTOR) {
// Uncomment the following line to log the IMU data to syslog for debugging purposes
// #define DEBUG_BNO085
#ifdef DEBUG_BNO085
                    float roll = bno085_.getRoll() * RAD_TO_DEG;
                    float pitch = bno085_.getPitch() * RAD_TO_DEG;
                    float yaw = bno085_.getYaw() * RAD_TO_DEG;

                    if (millis() >= nextUpdateTime) {
                        syslog(LOG_INFO, "%s BNO085 IMU data read complete %lu, roll: %0.2f, pitch: %0.2f, yaw: %0.2f", __FUNCTION__, millis(), roll, pitch, yaw);
                        nextUpdateTime = millis() + 500;
                    }
#endif
                }
                return true;  // IMU is fully initialized and running and we can use its data
            } else {
                syslog(LOG_INFO, "%s [WARNING] Data stream interrupted. Revalidating...", __FUNCTION__);
                imuState = STATE_DISCONNECTED;
            }
            break;
        }
        return false;  // if we don't return true from STATE_RUNNING, we are not fully initialized yet
        }

        void logImuDataUnavailable()
        {
            static unsigned long lastLogTime = 0;
            unsigned long currentTime = millis();
            if (currentTime - lastLogTime >= 1000) { // Log every 1 second
                syslog(LOG_INFO, "%s BNO085 IMU data not available %lu", __FUNCTION__, currentTime);
                lastLogTime = currentTime;
            }
        }
};

// ---------------------------------------------------------------------------
// ICM-42670-P (TDK InvenSense 6-axis, I2C 0x68 / 0x69). Self-contained Wire
// driver, written for the Yahboom YB-EET01 V2.0 -- whose documentation names a
// QMI8658 and whose bus answers at 0x68 with WHO_AM_I (0x75) = 0x67, which is
// this part. Datasheet DS-000451, register map rev 1.x; bank 0 only.
//
//   * +/-8 g (4096 LSB/g) and +/-1000 dps (32.768 LSB/dps), both at 200 Hz in
//     low-noise mode, UI filter 25 Hz: the base publishes at 50 Hz, so each
//     publish sees a settled, oversampled value.
//   * ONE burst per sample, 0x09..0x16: temperature, AX..AZ, GX..GZ, big-endian.
// ---------------------------------------------------------------------------
class ICM42670IMU : public IMUInterface
{
    private:
        static const uint8_t REG_MCLK_RDY          = 0x00;  // bit3 MCLK_RDY
        static const uint8_t REG_SIGNAL_PATH_RESET = 0x02;  // bit4 SOFT_RESET_DEVICE_CONFIG
        static const uint8_t REG_TEMP_DATA1        = 0x09;  // burst start
        static const uint8_t REG_PWR_MGMT0         = 0x1F;  // GYRO_MODE[3:2] ACCEL_MODE[1:0]
        static const uint8_t REG_GYRO_CONFIG0      = 0x20;  // GYRO_UI_FS_SEL[6:5] GYRO_ODR[3:0]
        static const uint8_t REG_ACCEL_CONFIG0     = 0x21;  // ACCEL_UI_FS_SEL[6:5] ACCEL_ODR[3:0]
        static const uint8_t REG_GYRO_CONFIG1      = 0x23;  // GYRO_UI_FILT_BW[2:0]
        static const uint8_t REG_ACCEL_CONFIG1     = 0x24;  // ACCEL_UI_FILT_BW[2:0]
        static const uint8_t REG_INTF_CONFIG0      = 0x35;  // bit4 SENSOR_DATA_ENDIAN (1 = big)
        static const uint8_t REG_INTF_CONFIG1      = 0x36;  // bit3 I3C_SDR_EN, bit2 I3C_DDR_EN
        static const uint8_t REG_INT_STATUS        = 0x3A;  // bit4 RESET_DONE_INT (clears on read)
        static const uint8_t REG_WHO_AM_I          = 0x75;  // -> 0x67
        static const uint8_t REG_BLK_SEL_W         = 0x79;  // MREG bank select, write side
        static const uint8_t REG_BLK_SEL_R         = 0x7C;  // MREG bank select, read side

        static const uint8_t SOFT_RESET            = 0x10;
        static const uint8_t I3C_EN_BITS           = 0x0C;  // INTF_CONFIG1: SDR | DDR
        static const uint8_t RESET_DONE            = 0x10;
        static const uint8_t DATA_BIG_ENDIAN       = 0x10;
        static const uint8_t PWR_LN_BOTH           = 0x0F;  // gyro LN, accel LN
        static const uint8_t GYRO_1000DPS_200HZ    = 0x28;  // FS 01 | ODR 1000 (200 Hz)
        static const uint8_t ACCEL_8G_200HZ        = 0x28;  // FS 01 | ODR 1000 (200 Hz)
        static const uint8_t FILT_BW_25HZ          = 0x06;
        static const uint8_t WHO_TRIES             = 3;

        static constexpr float ACCEL_LSB_PER_G  = 4096.0f;
        static constexpr float GYRO_LSB_PER_DPS = 32.768f;
        static constexpr float DEG_TO_RAD_F     = 0.017453292519943295f;
        static const uint8_t BURST_LEN = 14;    // 0x09..0x16

        uint8_t addr_ = 0x68;
        bool big_endian_ = true;                // INTF_CONFIG0 says; the reset default
        uint8_t who_try_ = 0;                   // which WHO_AM_I attempt answered
        geometry_msgs__msg__Vector3 accel_{};
        geometry_msgs__msg__Vector3 gyro_{};
        float temperature_c_ = 0.0f;
        uint32_t bursts_ok_ = 0;
        uint32_t bursts_failed_ = 0;

        void writeReg(uint8_t reg, uint8_t val)
        {
            Wire.beginTransmission(addr_);
            Wire.write(reg);
            Wire.write(val);
            Wire.endTransmission();
        }

        uint8_t readReg(uint8_t reg)
        {
            Wire.beginTransmission(addr_);
            Wire.write(reg);
            if (Wire.endTransmission(false) != 0)
                return 0xFF;
            if (Wire.requestFrom((int)addr_, 1) != 1)
                return 0xFF;
            return Wire.read();
        }

        bool readBlock(uint8_t reg, uint8_t *buf, uint8_t len)
        {
            Wire.beginTransmission(addr_);
            Wire.write(reg);
            if (Wire.endTransmission(false) != 0)
                return false;
            const uint8_t got = Wire.requestFrom((int)addr_, (int)len);
            for (uint8_t i = 0; i < got; i++)
            {
                const uint8_t b = Wire.read();
                if (i < len) buf[i] = b;
            }
            return got == len;
        }

        int16_t rd16(const uint8_t *p) const
        {
            return big_endian_ ? (int16_t)((uint16_t)p[0] << 8 | p[1])
                               : (int16_t)((uint16_t)p[1] << 8 | p[0]);
        }

        // The part answers WHO_AM_I at 0x68 or 0x69 (AP_AD0). One read is not
        // enough to conclude it is absent: on the Yahboom the first transaction
        // after the boot-time bus scan came back empty and every later one
        // answered 0x67, so an absent chip is three silent tries, not one.
        bool findChip()
        {
            const uint8_t cand[2] = { 0x68, 0x69 };
            for (who_try_ = 1; who_try_ <= WHO_TRIES; who_try_++)
            {
                for (uint8_t i = 0; i < 2; i++)
                {
                    addr_ = cand[i];
                    if (readReg(REG_WHO_AM_I) == 0x67)
                        return true;
                }
                delay(1);
            }
            who_try_ = 0;
            return false;
        }

        // Pure I2C, the way TDK's own driver starts: bank selects at 0, and
        // the I3C SDR/DDR modes off. With I3C enabled (the reset default) the
        // 50 ns I2C spike filter is not active, and the part listens for the
        // I3C broadcast address 0x7E -- which a bus scan that runs past 0x77
        // sends it. Done before the soft reset so the reset is delivered on a
        // clean interface, and again after it because the reset restores the
        // defaults.
        void pureI2C()
        {
            writeReg(REG_BLK_SEL_W, 0);
            writeReg(REG_BLK_SEL_R, 0);
            const uint8_t v = readReg(REG_INTF_CONFIG1);
            if (v != 0xFF && (v & I3C_EN_BITS))
                writeReg(REG_INTF_CONFIG1, v & (uint8_t)~I3C_EN_BITS);
        }

        bool sample()
        {
            uint8_t b[BURST_LEN];
            if (!readBlock(REG_TEMP_DATA1, b, BURST_LEN))
            {
                bursts_failed_++;
                return false;
            }
            bursts_ok_++;
            temperature_c_ = (float)rd16(&b[0]) / 128.0f + 25.0f;
            accel_.x = (float)rd16(&b[2]) / ACCEL_LSB_PER_G * g_to_accel_;
            accel_.y = (float)rd16(&b[4]) / ACCEL_LSB_PER_G * g_to_accel_;
            accel_.z = (float)rd16(&b[6]) / ACCEL_LSB_PER_G * g_to_accel_;
            gyro_.x = (float)rd16(&b[8])  / GYRO_LSB_PER_DPS * DEG_TO_RAD_F;
            gyro_.y = (float)rd16(&b[10]) / GYRO_LSB_PER_DPS * DEG_TO_RAD_F;
            gyro_.z = (float)rd16(&b[12]) / GYRO_LSB_PER_DPS * DEG_TO_RAD_F;
            return true;
        }

    protected:

    public:
        ICM42670IMU() {}

        // initBoard() began the bus with the config's pins and clock before the
        // probe ran; a bare Wire.begin() here would be a no-op on the ESP32 core
        // and a pin reset on others, so the driver does not call it.
        bool startSensor() override
        {
            if (!findChip())
            {
                Serial.println("[imu] icm42670: no WHO_AM_I 0x67 at 0x68/0x69 in 3 tries");
                return false;
            }

            pureI2C();
            writeReg(REG_SIGNAL_PATH_RESET, SOFT_RESET);
            delay(5);                            // the datasheet's 1 ms, with margin
            bool back = false;
            for (uint8_t i = 0; i < WHO_TRIES && !back; i++)
            {
                back = readReg(REG_WHO_AM_I) == 0x67;
                if (!back) delay(1);
            }
            if (!back)
            {
                Serial.printf("[imu] icm42670 @0x%02X: silent after soft reset\n", addr_);
                return false;
            }
            pureI2C();
            const uint8_t st = readReg(REG_INT_STATUS);   // clears RESET_DONE
            if (!(st & RESET_DONE))
            {
                Serial.printf("[imu] icm42670 @0x%02X: no RESET_DONE after soft reset (INT_STATUS 0x%02X)\n",
                              addr_, st);
                return false;
            }
            big_endian_ = (readReg(REG_INTF_CONFIG0) & DATA_BIG_ENDIAN) != 0;

            writeReg(REG_PWR_MGMT0, PWR_LN_BOTH);
            delay(2);                            // no register writes for 200 us after a mode change
            writeReg(REG_GYRO_CONFIG0, GYRO_1000DPS_200HZ);
            writeReg(REG_ACCEL_CONFIG0, ACCEL_8G_200HZ);
            writeReg(REG_GYRO_CONFIG1, FILT_BW_25HZ);
            writeReg(REG_ACCEL_CONFIG1, FILT_BW_25HZ);
            delay(100);                          // gyro start-up and filter settle
            const uint8_t pwr = readReg(REG_PWR_MGMT0);
            const uint8_t gcfg = readReg(REG_GYRO_CONFIG0);
            if ((pwr & 0x0F) != PWR_LN_BOTH || gcfg != GYRO_1000DPS_200HZ)
            {
                Serial.printf("[imu] icm42670 @0x%02X: config did not take (PWR_MGMT0 0x%02X, GYRO_CONFIG0 0x%02X)\n",
                              addr_, pwr, gcfg);
                return false;
            }
            if (!sample())
            {
                Serial.printf("[imu] icm42670 @0x%02X: burst read failed\n", addr_);
                return false;
            }
            Serial.printf("[imu] icm42670 @0x%02X: running, %.1f C, %s-endian data, WHO_AM_I answered on try %u\n",
                          addr_, temperature_c_, big_endian_ ? "big" : "little", who_try_);
            return true;
        }

        geometry_msgs__msg__Vector3 readGyroscope() override
        {
            sample();
            return gyro_;
        }

        geometry_msgs__msg__Vector3 readAccelerometer() override
        {
            return accel_;
        }

        uint8_t address() const { return addr_; }
        float temperatureC() const { return temperature_c_; }
        bool bigEndian() const { return big_endian_; }
        uint8_t whoTry() const { return who_try_; }
        uint32_t burstsOk() const { return bursts_ok_; }
        uint32_t burstsFailed() const { return bursts_failed_; }
};

#endif
//ADXL345 https://www.sparkfun.com/datasheets/Sensors/Accelerometer/ADXL345.pdf
//HMC8553L https://cdn-shop.adafruit.com/datasheets/HMC5883L_3-Axis_Digital_Compass_IC.pdf
//ITG320 https://www.sparkfun.com/datasheets/Sensors/Gyro/PS-ITG-3200-00-01.4.pdf


//MPU9150 https://www.invensense.com/wp-content/uploads/2015/02/PS-MPU-9250A-01-v1.1.pdf
//MPU9250 https://www.invensense.com/wp-content/uploads/2015/02/MPU-9150-Datasheet.pdf
//MPU6050 https://store.invensense.com/datasheets/invensense/MPU-6050_DataSheet_V3%204.pdf

//http://www.sureshjoshi.com/embedded/invensense-imus-what-to-know/
//https://stackoverflow.com/questions/19161872/meaning-of-lsb-unit-and-unit-lsb
