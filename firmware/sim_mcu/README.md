# Simulated MCU (`sim_mcu`)

Two ways to test `linorobot2_hardware` firmware without physical motors, encoders, or IMU:

## 1. Bare-MCU simulated wheels (`-D USE_SIM_WHEELS`)

Flash any supported board (ESP32, ESP32-S3, Pico, Pico 2, Teensy) with `-D USE_SIM_WHEELS`:

```bash
cd firmware
ROS_DISTRO=jazzy PLATFORMIO_BUILD_FLAGS="-D USE_SIM_WHEELS" pio run -e esp32s3 -t upload
```

`SimMotor` and `SimEncoder` (`firmware/lib/sim_wheel/sim_wheel.h`) couple the PID PWM output
to a first-order wheel model (`tau = 80 ms`), so publishing `/cmd_vel` drives `/odom/unfiltered`
and `/imu/data` through the real `Kinematics`, `PID`, `Odometry`, and micro-ROS stack on the MCU.

## 2. Linux host `sim_mcu` binary (no microcontroller required)

Compiles `firmware/src/firmware.ino` and its libraries natively on Linux (`amd64` or `arm64`)
against `rmw_microxrcedds` (`RMW_UXRCE_TRANSPORT=custom`), speaking real micro-ROS UDP4 to
`micro_ros_agent`:

```bash
# 1. Build the micro-ROS client workspace (once per ROS distro)
source /opt/ros/${ROS_DISTRO}/setup.bash
./firmware/sim_mcu/build_client_ws.sh /opt/sim_mcu_uros_ws ${ROS_DISTRO}

# 2. Build the sim_mcu executable
source /opt/sim_mcu_uros_ws/install/local_setup.bash
colcon build --base-paths firmware/sim_mcu --packages-select linorobot2_sim_mcu

# 3. Run against micro_ros_agent udp4 --port 8888
SIM_MCU_AGENT_IP=127.0.0.1 SIM_MCU_AGENT_PORT=8888 \
  ./install/linorobot2_sim_mcu/lib/linorobot2_sim_mcu/sim_mcu
```
