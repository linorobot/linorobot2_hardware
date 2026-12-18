cmake_minimum_required(VERSION 3.16)
project(linorobot2_sim_mcu C CXX)

find_package(ament_cmake REQUIRED)
find_package(rcl REQUIRED)
find_package(rclc REQUIRED)
find_package(rmw_microxrcedds REQUIRED)
find_package(microxrcedds_client REQUIRED)
find_package(micro_ros_utilities REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)

get_filename_component(REPO_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../.." ABSOLUTE)
set(FIRMWARE_DIR "${REPO_ROOT}/firmware")
set(CONFIG_DIR "${REPO_ROOT}/config")

# Copy firmware.ino as a C++ translation unit in the build directory so
# CMake compiles it as CXX without modifying the source tree.
configure_file(
  "${FIRMWARE_DIR}/src/firmware.ino"
  "${CMAKE_CURRENT_BINARY_DIR}/firmware_src.cpp"
  COPYONLY
)

add_executable(sim_mcu
  host_main.cpp
  "${CMAKE_CURRENT_BINARY_DIR}/firmware_src.cpp"
  "${FIRMWARE_DIR}/lib/kinematics/kinematics.cpp"
  "${FIRMWARE_DIR}/lib/pid/pid.cpp"
  "${FIRMWARE_DIR}/lib/odometry/odometry.cpp"
  "${FIRMWARE_DIR}/lib/battery/battery.cpp"
  "${FIRMWARE_DIR}/lib/range/range.cpp"
  "${FIRMWARE_DIR}/lib/lidar/lidar.cpp"
)

target_compile_definitions(sim_mcu PRIVATE
  ARDUINO=10819
  USE_SIM_WHEELS
  USE_SIM_MCU_HOST
  MICRO_ROS_TRANSPORT_ARDUINO_WIFI
  USE_STAY_CONNECTED
)

target_include_directories(sim_mcu PRIVATE
  "${CMAKE_CURRENT_SOURCE_DIR}/shim"
  "${CONFIG_DIR}"
  "${FIRMWARE_DIR}/lib/sim_wheel"
  "${FIRMWARE_DIR}/lib/motor"
  "${FIRMWARE_DIR}/lib/encoder"
  "${FIRMWARE_DIR}/lib/kinematics"
  "${FIRMWARE_DIR}/lib/pid"
  "${FIRMWARE_DIR}/lib/odometry"
  "${FIRMWARE_DIR}/lib/imu"
  "${FIRMWARE_DIR}/lib/battery"
  "${FIRMWARE_DIR}/lib/range"
  "${FIRMWARE_DIR}/lib/env"
  "${FIRMWARE_DIR}/lib/lidar"
  "${FIRMWARE_DIR}/lib/syslog"
  "${FIRMWARE_DIR}/lib/wifi"
)

function(lino_link tgt)
  foreach(pkg ${ARGN})
    if(TARGET ${pkg}::${pkg})
      target_link_libraries(${tgt} ${pkg}::${pkg})
    elseif(DEFINED ${pkg}_TARGETS)
      target_link_libraries(${tgt} ${${pkg}_TARGETS})
    else()
      target_include_directories(${tgt} PRIVATE ${${pkg}_INCLUDE_DIRS})
      target_link_libraries(${tgt} ${${pkg}_LIBRARIES})
    endif()
  endforeach()
endfunction()

lino_link(sim_mcu
  rcl rclc rmw_microxrcedds micro_ros_utilities
  geometry_msgs nav_msgs sensor_msgs
)
target_link_libraries(sim_mcu microxrcedds_client pthread m)

install(TARGETS sim_mcu DESTINATION lib/${PROJECT_NAME})
ament_package()
