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
#include <Arduino.h>
#include <micro_ros_platformio.h>
#include <limits.h>
#include <math.h>
#include <stdio.h>
#if defined(__linux__)
#include <stdlib.h>
#elif defined(ESP32)
#include <esp_timer.h>
#include <sys/time.h>
#elif defined(ARDUINO_ARCH_RP2040)
#include <pico/time.h>
#endif

#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <micro_ros_utilities/string_utilities.h>

#include <nav_msgs/msg/odometry.h>
#include <sensor_msgs/msg/imu.h>
#include <sensor_msgs/msg/magnetic_field.h>
#include <sensor_msgs/msg/battery_state.h>
#include <sensor_msgs/msg/range.h>
#include <sensor_msgs/msg/fluid_pressure.h>
#include <sensor_msgs/msg/temperature.h>
#include <sensor_msgs/msg/relative_humidity.h>
#include <geometry_msgs/msg/twist.h>
#include <geometry_msgs/msg/vector3.h>

#include "config.h"
#include "syslog.h"
#include "motor.h"
#include "kinematics.h"
#include "pid.h"
#include "odometry.h"
#include "imu.h"
#include "mag.h"
#define ENCODER_USE_INTERRUPTS
#define ENCODER_OPTIMIZE_INTERRUPTS
#include "encoder.h"
#include "battery.h"
#include "range.h"
#include "env.h"
#include "lidar.h"
#include "wifis.h"
#include "ota.h"

#ifdef MICRO_ROS_TRANSPORT_ARDUINO_WIFI
// remove wifi initialization code from wifi transport
static inline void set_microros_net_transports(IPAddress agent_ip, uint16_t agent_port)
{
    static struct micro_ros_agent_locator locator;
    locator.address = agent_ip;
    locator.port = agent_port;

    rmw_uros_set_custom_transport(
        false,
        (void *) &locator,
        platformio_transport_open,
        platformio_transport_close,
        platformio_transport_write,
        platformio_transport_read
    );
}
#endif

#ifndef NODE_NAME
#define NODE_NAME "linorobot_base_node"
#endif
#ifndef TOPIC_PREFIX
#define TOPIC_PREFIX
#endif
#ifndef CONTROL_TIMER
#define CONTROL_TIMER 20 // 50Hz
#endif
#ifndef CMD_VEL_TIMEOUT_MS
#define CMD_VEL_TIMEOUT_MS 200
#endif
#ifndef BATTERY_TIMER
#define BATTERY_TIMER 2000 // 2 sec
#endif
#ifndef RANGE_TIMER
#define RANGE_TIMER 100 // 10Hz
#endif
#ifndef ENV_TIMER
#define ENV_TIMER 1000 // 1Hz (BMP280/BME280 pressure/temperature/humidity)
#endif
#ifndef ROS_DOMAIN_ID
#define ROS_DOMAIN_ID 0
#endif
#ifndef AGENT_PING_INTERVAL_MS
#define AGENT_PING_INTERVAL_MS 200
#endif
#ifndef AGENT_PING_TIMEOUT_MS
#define AGENT_PING_TIMEOUT_MS 100
#endif
#ifndef AGENT_PING_ATTEMPTS
#define AGENT_PING_ATTEMPTS 1
#endif
#ifndef AGENT_LOSS_MS
#define AGENT_LOSS_MS 1000
#endif
#ifndef TIME_RESYNC_MS
#define TIME_RESYNC_MS 30000
#endif

// Default RCCHECK: log the failure, flash the status LED twice so the board
// is visibly retrying even without USE_SYSLOG, then abort entity creation.
// flashLED blocks ~1.3 s, which is harmless here: the agent is not connected
// yet and the motors are stopped.
#ifndef RCCHECK
#define RCCHECK(fn) { rcl_ret_t temp_rc = fn; if((temp_rc != RCL_RET_OK)){ \
    syslog(LOG_ERR, "%s: %s failed (rc %d), retrying", __FUNCTION__, #fn, (int)temp_rc); \
    flashLED(2); \
    return false;}}
#endif
#ifndef RCSOFTCHECK
#define RCSOFTCHECK(fn) { rcl_ret_t temp_rc = fn; if((temp_rc != RCL_RET_OK)){}}
#endif
#define EXECUTE_EVERY_N_MS(MS, X)  do { \
  static volatile int64_t init = -1; \
  if (init == -1) { init = uxr_millis();} \
  if (uxr_millis() - init > MS) { X; init = uxr_millis();} \
} while (0)

// Same as EXECUTE_EVERY_N_MS but the FIRST fire is delayed by PHASE ms. All
// plain EXECUTE_EVERY_N_MS blocks seed their timer on the same publishData()
// call, so low-rate publishers (battery, sonar, barometer) keep landing on the
// same 50 Hz control cycle and burst into one serialization window together
// with imu/odom/mag. Giving each a distinct PHASE (a multiple of CONTROL_TIMER,
// and not a common divisor of the periods) spreads them onto different cycles.
#define EXECUTE_EVERY_N_MS_PHASED(MS, PHASE, X)  do { \
  static volatile int64_t init = -1; \
  if (init == -1) { init = uxr_millis() - (int64_t)(MS) + (int64_t)(PHASE);} \
  if (uxr_millis() - init > MS) { X; init = uxr_millis();} \
} while (0)

rcl_publisher_t odom_publisher;
rcl_publisher_t imu_publisher;
rcl_publisher_t mag_publisher;
rcl_subscription_t twist_subscriber;
rcl_publisher_t battery_publisher;
rcl_publisher_t range_publisher;

nav_msgs__msg__Odometry odom_msg;
sensor_msgs__msg__Imu imu_msg;
sensor_msgs__msg__MagneticField mag_msg;
geometry_msgs__msg__Twist twist_msg;
sensor_msgs__msg__BatteryState battery_msg;
sensor_msgs__msg__Range range_msg;

#if defined(USE_BMP280)
rcl_publisher_t pressure_publisher;
rcl_publisher_t temperature_publisher;
rcl_publisher_t humidity_publisher;
sensor_msgs__msg__FluidPressure pressure_msg;
sensor_msgs__msg__Temperature temperature_msg;
sensor_msgs__msg__RelativeHumidity humidity_msg;
static bool env_present = false;
#endif

rclc_executor_t executor;
rclc_support_t support;
rcl_allocator_t allocator;
rcl_node_t node;
rcl_timer_t control_timer;

unsigned long long time_offset = 0;
unsigned long prev_cmd_time = 0;
unsigned long prev_odom_update = 0;
float prev_voltage;
static bool ping_failing = false;
static unsigned long ping_fail_since_ms = 0;

enum states 
{
  WAITING_AGENT,
  AGENT_AVAILABLE,
  AGENT_CONNECTED,
  AGENT_DISCONNECTED
} state;

Encoder motor1_encoder(MOTOR1_ENCODER_A, MOTOR1_ENCODER_B, COUNTS_PER_REV1, MOTOR1_ENCODER_INV);
Encoder motor2_encoder(MOTOR2_ENCODER_A, MOTOR2_ENCODER_B, COUNTS_PER_REV2, MOTOR2_ENCODER_INV);
Encoder motor3_encoder(MOTOR3_ENCODER_A, MOTOR3_ENCODER_B, COUNTS_PER_REV3, MOTOR3_ENCODER_INV);
Encoder motor4_encoder(MOTOR4_ENCODER_A, MOTOR4_ENCODER_B, COUNTS_PER_REV4, MOTOR4_ENCODER_INV);

Motor motor1_controller(PWM_FREQUENCY, PWM_BITS, MOTOR1_INV, MOTOR1_PWM, MOTOR1_IN_A, MOTOR1_IN_B);
Motor motor2_controller(PWM_FREQUENCY, PWM_BITS, MOTOR2_INV, MOTOR2_PWM, MOTOR2_IN_A, MOTOR2_IN_B);
Motor motor3_controller(PWM_FREQUENCY, PWM_BITS, MOTOR3_INV, MOTOR3_PWM, MOTOR3_IN_A, MOTOR3_IN_B);
Motor motor4_controller(PWM_FREQUENCY, PWM_BITS, MOTOR4_INV, MOTOR4_PWM, MOTOR4_IN_A, MOTOR4_IN_B);

PID motor1_pid(PWM_MIN, PWM_MAX, K_P, K_I, K_D);
PID motor2_pid(PWM_MIN, PWM_MAX, K_P, K_I, K_D);
PID motor3_pid(PWM_MIN, PWM_MAX, K_P, K_I, K_D);
PID motor4_pid(PWM_MIN, PWM_MAX, K_P, K_I, K_D);

Kinematics kinematics(
    Kinematics::LINO_BASE, 
    MOTOR_MAX_RPM, 
    MAX_RPM_RATIO, 
    MOTOR_OPERATING_VOLTAGE, 
    MOTOR_POWER_MAX_VOLTAGE, 
    WHEEL_DIAMETER, 
    LR_WHEELS_DISTANCE
);

Odometry odometry;
IMU imu;
MAG mag;

#ifndef BAUDRATE
#define BAUDRATE 921600
#endif

// Forward declarations so firmware.ino also compiles as standard C++ (e.g. host sim_mcu)
bool createEntities();
bool destroyEntities();
void fullStop();
void moveBase();
void publishData();
bool syncTime(int timeout_ms = 1000);
static void resyncTime();
struct timespec getTime();
void flashLED(int n_times);

#if defined(ESP32) && defined(WDT_TIMEOUT)
#include <esp_task_wdt.h>
static void initTaskWdt(void)
{
#if defined(ESP_IDF_VERSION_MAJOR) && (ESP_IDF_VERSION_MAJOR >= 5)
    esp_task_wdt_config_t cfg = {};
    cfg.timeout_ms = (uint32_t)(WDT_TIMEOUT) * 1000U;
    cfg.idle_core_mask = 0;
    cfg.trigger_panic = true;
    if (esp_task_wdt_init(&cfg) == ESP_ERR_INVALID_STATE) {
        esp_task_wdt_reconfigure(&cfg);
    }
#else
    esp_task_wdt_init(WDT_TIMEOUT, true);
#endif
    esp_task_wdt_add(NULL);
}
#endif

void setup() 
{
    // put motors in neutral first; must run after the scheduler starts
    motor1_controller.begin();
    motor2_controller.begin();
    motor3_controller.begin();
    motor4_controller.begin();
    pinMode(LED_PIN, OUTPUT);
#ifdef ESP32
    {
        struct timeval tv0 = {0, 0};
        settimeofday(&tv0, NULL);
    }
    Serial.setRxBufferSize(1024);
#if !ARDUINO_USB_CDC_ON_BOOT
    Serial.setTxBufferSize(1024);
#endif
#endif
    Serial.begin(BAUDRATE);

#ifdef BOARD_INIT // board specific setup, must include Wire.begin
    BOARD_INIT
#else
    Wire.begin();
#endif

    initWifis();
    initOta(fullStop);
    bool imu_ok = imu.init();
    if (!imu_ok) // take IMU failure as fatal
    {
        Serial.println("IMU init failed");
        syslog(LOG_INFO, "%s IMU init failed %lu", __FUNCTION__, millis());
        while (1)
        {
            flashLED(3); // flash 3 times
            runWifis();
            runOta();
        }
    }
    bool mag_ok = mag.init();
    if (!mag_ok) // take mag failure as fatal
    {
        Serial.println("MAG init failed");
        syslog(LOG_INFO, "%s MAG init failed %lu", __FUNCTION__, millis());
        while (1)
        {
            flashLED(4); // flash 4 times
            runWifis();
            runOta();
        }
    }
    initBattery();
    initRange();
#if defined(USE_BMP280)
    env_present = initEnv();
    if (env_present)
    {
        pressure_msg.header.frame_id = micro_ros_string_utilities_set(pressure_msg.header.frame_id, "base_link");
        temperature_msg.header.frame_id = micro_ros_string_utilities_set(temperature_msg.header.frame_id, "base_link");
        humidity_msg.header.frame_id = micro_ros_string_utilities_set(humidity_msg.header.frame_id, "base_link");
#ifdef ENV_COV
        const double env_cov[3] = ENV_COV;   // { pressure Pa^2, temperature C^2, humidity (0..1)^2 }
        pressure_msg.variance = env_cov[0];
        temperature_msg.variance = env_cov[1];
        humidity_msg.variance = env_cov[2];
#endif
        syslog(LOG_INFO, "%s %s ready @ 1Hz %lu", __FUNCTION__, envHasHumidity() ? "BME280" : "BMP280", millis());
    }
    else
    {
        syslog(LOG_WARNING, "%s BMP280/BME280 not found (0x76/0x77) %lu", __FUNCTION__, millis());
    }
#endif
    initLidar(); // after wifi connected
    battery_msg = getBattery();
    prev_voltage = battery_msg.voltage;

#ifdef MICRO_ROS_TRANSPORT_ARDUINO_WIFI
    set_microros_net_transports(AGENT_IP, AGENT_PORT);
#else
    set_microros_serial_transports(Serial);
#endif

#ifdef BOARD_INIT_LATE // board specific setup
    BOARD_INIT_LATE
#endif
#if defined(ESP32) && defined(WDT_TIMEOUT)
    initTaskWdt();
#endif
    syslog(LOG_INFO, "%s Ready %lu", __FUNCTION__, millis());
}

void loop() {
    switch (state) 
    {
        case WAITING_AGENT:
            EXECUTE_EVERY_N_MS(500, state = (RMW_RET_OK == rmw_uros_ping_agent(100, 1)) ? AGENT_AVAILABLE : WAITING_AGENT;);
            break;
        case AGENT_AVAILABLE:
            syslog(LOG_INFO, "%s agent available %lu", __FUNCTION__, millis());
            ping_failing = false;
            state = (true == createEntities()) ? AGENT_CONNECTED : WAITING_AGENT;
            if (state == WAITING_AGENT) 
            {
                destroyEntities();
            }
            break;
        case AGENT_CONNECTED:
            resyncTime();
#ifndef USE_STAY_CONNECTED // Stay connected. Do not ping.
            EXECUTE_EVERY_N_MS(AGENT_PING_INTERVAL_MS, {
                if (RMW_RET_OK == rmw_uros_ping_agent(AGENT_PING_TIMEOUT_MS, AGENT_PING_ATTEMPTS)) {
                    ping_failing = false;
                } else if (!ping_failing) {
                    ping_failing = true;
                    ping_fail_since_ms = millis();
                } else if (millis() - ping_fail_since_ms >= (unsigned long)(AGENT_LOSS_MS)) {
                    ping_failing = false;
                    state = AGENT_DISCONNECTED;
                }
            });
#endif
            if (state == AGENT_CONNECTED) 
            {
                rclc_executor_spin_some(&executor, RCL_MS_TO_NS(100));
                // Enforce cmd_vel watchdog independently of executor/timer callbacks
                if (prev_cmd_time == 0 || (millis() - prev_cmd_time) >= CMD_VEL_TIMEOUT_MS)
                {
                    fullStop();
                }
            }
            break;
        case AGENT_DISCONNECTED:
            syslog(LOG_INFO, "%s agent disconnected %lu", __FUNCTION__, millis());
            ping_failing = false;
            fullStop();
            destroyEntities();
            state = WAITING_AGENT;
            break;
        default:
            break;
    }
    runWifis(fullStop);
    runOta();
#if defined(ESP32) && defined(WDT_TIMEOUT)
    esp_task_wdt_reset();
#endif
#ifdef BOARD_LOOP // board specific loop
    BOARD_LOOP
#endif
}

void controlCallback(rcl_timer_t * timer, int64_t last_call_time) 
{
    RCLC_UNUSED(last_call_time);
    if (timer != NULL) 
    {
       moveBase();
       publishData();
    }
}

void twistCallback(const void * msgin) 
{
    (void)msgin;
    if (!isfinite(twist_msg.linear.x) || !isfinite(twist_msg.linear.y) || !isfinite(twist_msg.angular.z))
    {
        fullStop();
        return;
    }
    digitalWrite(LED_PIN, !digitalRead(LED_PIN));

    prev_cmd_time = millis();
}

bool createEntities()
{
    syslog(LOG_INFO, "%s %lu", __FUNCTION__, millis());
    allocator = rcl_get_default_allocator();
    // create init_options with configurable ROS_DOMAIN_ID
    rcl_init_options_t init_options = rcl_get_zero_initialized_init_options();
    RCCHECK(rcl_init_options_init(&init_options, allocator));
    size_t domain_id = (size_t)(ROS_DOMAIN_ID);
#if defined(__linux__)
    if (const char *env_domain = getenv("ROS_DOMAIN_ID")) {
        if (*env_domain) {
            domain_id = (size_t)strtoul(env_domain, NULL, 10);
        }
    }
#endif
    const rcl_ret_t domain_rc = rcl_init_options_set_domain_id(&init_options, domain_id);
    if (domain_rc != RCL_RET_OK) {
        (void)rcl_init_options_fini(&init_options);
    }
    RCCHECK(domain_rc);
    const rcl_ret_t support_rc = rclc_support_init_with_options(&support, 0, NULL, &init_options, &allocator);
    (void)rcl_init_options_fini(&init_options);
    RCCHECK(support_rc);
    // create node
    RCCHECK(rclc_node_init_default(&node, NODE_NAME, "", &support));
    // create odometry publisher
    RCCHECK(rclc_publisher_init_default( 
        &odom_publisher, 
        &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(nav_msgs, msg, Odometry),
        TOPIC_PREFIX "odom/unfiltered"
    ));
    // create IMU publisher
    RCCHECK(rclc_publisher_init_default( 
        &imu_publisher, 
        &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Imu),
    // if we have magnetomter, use imu/data_raw for madgwick filter
#ifndef USE_FAKE_MAG
        TOPIC_PREFIX "imu/data_raw"
#else
        TOPIC_PREFIX "imu/data"
#endif
    ));
#ifndef USE_FAKE_MAG
    RCCHECK(rclc_publisher_init_default(
        &mag_publisher,
        &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, MagneticField),
        TOPIC_PREFIX "imu/mag"
    ));
#endif
#if defined(BATTERY_PIN) || defined(USE_INA219)
    // create battery pyblisher
    RCCHECK(rclc_publisher_init_default(
    &battery_publisher,
    &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, BatteryState),
    TOPIC_PREFIX "battery"
    ));
#endif
#ifdef ECHO_PIN
    // create range pyblisher
    RCCHECK(rclc_publisher_init_default(
    &range_publisher,
    &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Range),
    TOPIC_PREFIX "sonar"
    ));
#endif
#if defined(USE_BMP280)
    if (env_present)
    {
        RCCHECK(rclc_publisher_init_default(
            &pressure_publisher, &node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, FluidPressure),
            TOPIC_PREFIX "pressure"));
        RCCHECK(rclc_publisher_init_default(
            &temperature_publisher, &node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Temperature),
            TOPIC_PREFIX "temperature"));
        if (envHasHumidity())
            RCCHECK(rclc_publisher_init_default(
                &humidity_publisher, &node,
                ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, RelativeHumidity),
                TOPIC_PREFIX "humidity"));
    }
#endif
    // create twist command subscriber
    RCCHECK(rclc_subscription_init_default( 
        &twist_subscriber, 
        &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist),
        TOPIC_PREFIX "cmd_vel"
    ));
    // create timer for actuating the motors at 50 Hz (1000/20)
    const unsigned int control_timeout = 20;
    RCCHECK(rclc_timer_init_default2( 
        &control_timer, 
        &support,
        RCL_MS_TO_NS(control_timeout),
        (rcl_timer_callback_t) controlCallback,
        true
    ));
    executor = rclc_executor_get_zero_initialized_executor();
    RCCHECK(rclc_executor_init(&executor, &support.context, 2, & allocator));
    RCCHECK(rclc_executor_add_subscription(
        &executor, 
        &twist_subscriber, 
        &twist_msg, 
        &twistCallback, 
        ON_NEW_DATA
    ));
    RCCHECK(rclc_executor_add_timer(&executor, &control_timer));

    // synchronize time with the agent
    syncTime();
    prev_odom_update = millis();
    prev_cmd_time = 0;
    digitalWrite(LED_PIN, HIGH);

    return true;
}

bool destroyEntities()
{
    syslog(LOG_INFO, "%s %lu", __FUNCTION__, millis());
    rmw_context_t * rmw_context = rcl_context_get_rmw_context(&support.context);
    (void) rmw_uros_set_context_entity_destroy_session_timeout(rmw_context, 0);

    RCSOFTCHECK(rcl_publisher_fini(&odom_publisher, &node));
    RCSOFTCHECK(rcl_publisher_fini(&imu_publisher, &node));
#ifndef USE_FAKE_MAG
    RCSOFTCHECK(rcl_publisher_fini(&mag_publisher, &node));
#endif
#if defined(BATTERY_PIN) || defined(USE_INA219)
    RCSOFTCHECK(rcl_publisher_fini(&battery_publisher, &node));
#endif
#ifdef ECHO_PIN
    RCSOFTCHECK(rcl_publisher_fini(&range_publisher, &node));
#endif
#if defined(USE_BMP280)
    if (env_present)
    {
        RCSOFTCHECK(rcl_publisher_fini(&pressure_publisher, &node));
        RCSOFTCHECK(rcl_publisher_fini(&temperature_publisher, &node));
        if (envHasHumidity())
            RCSOFTCHECK(rcl_publisher_fini(&humidity_publisher, &node));
    }
#endif
    RCSOFTCHECK(rcl_subscription_fini(&twist_subscriber, &node));
    RCSOFTCHECK(rcl_timer_fini(&control_timer));
    RCSOFTCHECK(rclc_executor_fini(&executor));
    RCSOFTCHECK(rcl_node_fini(&node))
    RCSOFTCHECK(rclc_support_fini(&support));

    digitalWrite(LED_PIN, HIGH);
    
    return true;
}

void fullStop()
{
    twist_msg.linear.x = 0.0;
    twist_msg.linear.y = 0.0;
    twist_msg.angular.z = 0.0;

    motor1_pid.reset();
    motor2_pid.reset();
    motor3_pid.reset();
    motor4_pid.reset();

    motor1_controller.brake();
    motor2_controller.brake();
    motor3_controller.brake();
    motor4_controller.brake();
}

void moveBase()
{
    // get the current speed of each motor
    float current_rpm1 = motor1_encoder.getRPM();
    float current_rpm2 = motor2_encoder.getRPM();
    float current_rpm3 = motor3_encoder.getRPM();
    float current_rpm4 = motor4_encoder.getRPM();

    // brake if there's no command received, or when it's only the first command sent,
    // or if a non-finite command was received
    bool stop_motors = (prev_cmd_time == 0) ||
                       ((millis() - prev_cmd_time) >= CMD_VEL_TIMEOUT_MS) ||
                       !isfinite(twist_msg.linear.x) ||
                       !isfinite(twist_msg.linear.y) ||
                       !isfinite(twist_msg.angular.z);
#ifdef BATTERY_CUTOFF_VOLTAGE
    if (prev_voltage > 1.0f && prev_voltage < BATTERY_CUTOFF_VOLTAGE)
    {
        stop_motors = true;
    }
#endif
    if (stop_motors)
    {
        fullStop();
        digitalWrite(LED_PIN, HIGH);
    }
    else
    {
        // get the required rpm for each motor based on required velocities, and base used
        Kinematics::rpm req_rpm = kinematics.getRPM(
            twist_msg.linear.x, 
            twist_msg.linear.y, 
            twist_msg.angular.z
        );

        // the required rpm is capped at -/+ MAX_RPM to prevent the PID from having too much error
        // the PWM value sent to the motor driver is the calculated PID based on required RPM vs measured RPM
        motor1_controller.spin(motor1_pid.compute(req_rpm.motor1, current_rpm1));
        motor2_controller.spin(motor2_pid.compute(req_rpm.motor2, current_rpm2));
        motor3_controller.spin(motor3_pid.compute(req_rpm.motor3, current_rpm3));
        motor4_controller.spin(motor4_pid.compute(req_rpm.motor4, current_rpm4));
    }

    Kinematics::velocities current_vel = kinematics.getVelocities(
        current_rpm1, 
        current_rpm2, 
        current_rpm3, 
        current_rpm4
    );

    unsigned long now = millis();
    float vel_dt = (prev_odom_update == 0) ? 0.0f : (now - prev_odom_update) / 1000.0f;
    prev_odom_update = now;
    // Guard against large dt spikes after reconnect or long stalls
    if (vel_dt > 0.5f)
    {
        vel_dt = 0.0f;
    }
    odometry.update(
        vel_dt, 
        current_vel.linear_x, 
        current_vel.linear_y, 
        current_vel.angular_z
    );
}

void publishData()
{
#ifdef BATTERY_DIP
    static unsigned skip_dip = 0;
#endif
    odom_msg = odometry.getData();
    imu_msg = imu.getData();
#ifdef USE_FAKE_IMU
    imu_msg.angular_velocity.z = odom_msg.twist.twist.angular.z;
#endif
    mag_msg = mag.getData();
#ifdef MAG_BIAS
    const float mag_bias[3] = MAG_BIAS;
    mag_msg.magnetic_field.x -= mag_bias[0];
    mag_msg.magnetic_field.y -= mag_bias[1];
    mag_msg.magnetic_field.z -= mag_bias[2];
#endif

    struct timespec time_stamp = getTime();

    odom_msg.header.stamp.sec = time_stamp.tv_sec;
    odom_msg.header.stamp.nanosec = time_stamp.tv_nsec;

    imu_msg.header.stamp.sec = time_stamp.tv_sec;
    imu_msg.header.stamp.nanosec = time_stamp.tv_nsec;

#ifndef USE_FAKE_MAG
    mag_msg.header.stamp.sec = time_stamp.tv_sec;
    mag_msg.header.stamp.nanosec = time_stamp.tv_nsec;
#endif

    RCSOFTCHECK(rcl_publish(&imu_publisher, &imu_msg, NULL));
#ifndef USE_FAKE_MAG
    RCSOFTCHECK(rcl_publish(&mag_publisher, &mag_msg, NULL));
#endif
    RCSOFTCHECK(rcl_publish(&odom_publisher, &odom_msg, NULL));
#if defined(BATTERY_PIN) || defined(USE_INA219)
    battery_msg = getBattery();
    battery_msg.header.stamp.sec = time_stamp.tv_sec;
    battery_msg.header.stamp.nanosec = time_stamp.tv_nsec;
#ifdef BATTERY_DIP
    if (!skip_dip && battery_msg.voltage > 1.0  && battery_msg.voltage < prev_voltage * BATTERY_DIP) {
        RCSOFTCHECK(rcl_publish(&battery_publisher, &battery_msg, NULL));
    syslog(LOG_WARNING, "%s voltage dip %.2f", __FUNCTION__, battery_msg.voltage);
        skip_dip = 5;
    }
    if (skip_dip) skip_dip--;
#endif
    battery_msg.voltage = prev_voltage = battery_msg.voltage * 0.01 + prev_voltage * 0.99;
    // PHASE 40 ms — keep /battery off the cycle /sonar and /pressure ride on.
    EXECUTE_EVERY_N_MS_PHASED(BATTERY_TIMER, 40, {
        getBatteryPercentage(&battery_msg);
        RCSOFTCHECK(rcl_publish(&battery_publisher, &battery_msg, NULL)) });
#endif
#ifdef ECHO_PIN
    EXECUTE_EVERY_N_MS(RANGE_TIMER, {
        range_msg = getRange();
        range_msg.header.stamp.sec = time_stamp.tv_sec;
        range_msg.header.stamp.nanosec = time_stamp.tv_nsec;
        RCSOFTCHECK(rcl_publish(&range_publisher, &range_msg, NULL)) });
#endif
#if defined(USE_BMP280)
    // PHASE 60 ms — the barometer's 1 Hz burst lands between the /sonar (≈20 ms)
    // and /battery (40 ms) cycles, not on top of them.
    if (env_present)
        EXECUTE_EVERY_N_MS_PHASED(ENV_TIMER, 60, {
            EnvData e = readEnv();
            if (e.valid)
            {
                pressure_msg.header.stamp.sec = time_stamp.tv_sec;
                pressure_msg.header.stamp.nanosec = time_stamp.tv_nsec;
                pressure_msg.fluid_pressure = e.pressure;
                temperature_msg.header.stamp = pressure_msg.header.stamp;
                temperature_msg.temperature = e.temperature;
                RCSOFTCHECK(rcl_publish(&pressure_publisher, &pressure_msg, NULL));
                RCSOFTCHECK(rcl_publish(&temperature_publisher, &temperature_msg, NULL));
                if (envHasHumidity())
                {
                    humidity_msg.header.stamp = pressure_msg.header.stamp;
                    humidity_msg.relative_humidity = e.humidity;
                    RCSOFTCHECK(rcl_publish(&humidity_publisher, &humidity_msg, NULL));
                }
            }
        });
#endif
}

#define TIME_EPOCH_MIN_S 1700000000LL // 2023-11: reject unsynced/implausible agent clocks
static int64_t epoch_offset_us = 0;
static bool time_synced = false;

static inline int64_t monotonicUs()
{
#if defined(ESP32)
    return (int64_t)esp_timer_get_time();
#elif defined(ARDUINO_ARCH_RP2040)
    return (int64_t)time_us_64();
#else
    return (int64_t)millis() * 1000LL;
#endif
}

bool syncTime(int timeout_ms)
{
#if defined(__linux__)
    (void)timeout_ms;
    time_synced = true;
    return true;
#else
    // get the current time from the agent (never mutate CLOCK_REALTIME on MCU)
    if (rmw_uros_sync_session(timeout_ms) != RMW_RET_OK || !rmw_uros_epoch_synchronized())
        return false;
    const int64_t epoch_us = rmw_uros_epoch_nanos() / 1000;
    const int64_t now_us = monotonicUs();
    const int64_t epoch_s = epoch_us / 1000000;
    if (epoch_s < TIME_EPOCH_MIN_S || epoch_s > INT32_MAX) {
        syslog(LOG_WARNING, "%s implausible epoch %lld s refused %lu",
               __FUNCTION__, (long long)epoch_s, millis());
        return false;
    }
    epoch_offset_us = epoch_us - now_us;
    time_offset = (unsigned long long)(epoch_offset_us / 1000);
    time_synced = true;
    return true;
#endif
}

static void resyncTime()
{
#if !defined(__linux__)
    if (!time_synced) {
        EXECUTE_EVERY_N_MS(1000, { syncTime(50); });
    } else if (TIME_RESYNC_MS > 0) {
        EXECUTE_EVERY_N_MS(TIME_RESYNC_MS, { syncTime(50); });
    }
#endif
}

struct timespec getTime()
{
    struct timespec tp = {0};
#if defined(__linux__)
    clock_gettime(CLOCK_REALTIME, &tp);
#else
    const int64_t us = monotonicUs() + epoch_offset_us;
    tp.tv_sec = (time_t)(us / 1000000);
    tp.tv_nsec = (long)((us % 1000000) * 1000);
#endif
    return tp;
}

void flashLED(int n_times)
{
    for(int i=0; i<n_times; i++)
    {
        digitalWrite(LED_PIN, HIGH);
        delay(150);
        digitalWrite(LED_PIN, LOW);
        delay(150);
    }
    delay(1000);
}
