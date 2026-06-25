cmake_minimum_required(VERSION 3.20)
project(lyenbot_dds_monitor LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# 本文件在 example/dds_cpp/，仓库根为 ../..
get_filename_component(LYENBOT_SDK_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../.." ABSOLUTE)
set(MOTOR_SDK_GEN_DIR "${LYENBOT_SDK_ROOT}/unitree_port/dds_gen")

# 与 unitree_port 一致：unitree_sdk2 与 lyenbot_sdk 同级
set(UNITREE_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../../unitree_sdk2" CACHE PATH "unitree_sdk2 根目录（含 lib、thirdparty）")

if(NOT EXISTS "${UNITREE_ROOT}/lib/${CMAKE_SYSTEM_PROCESSOR}/libunitree_sdk2.a")
  message(WARNING "未找到 ${UNITREE_ROOT}/lib/${CMAKE_SYSTEM_PROCESSOR}/libunitree_sdk2.a ，请配置: cmake .. -DUNITREE_ROOT=/路径/unitree_sdk2")
endif()

## 仅 dds_monitor：dds_types + CycloneDDS（不链 sdk_core / joystick / tf2）
add_executable(dds_monitor_support_unitree_sdk
  ${CMAKE_CURRENT_SOURCE_DIR}/dds_monitor.cpp
)

target_include_directories(dds_monitor_support_unitree_sdk PRIVATE
  ${LYENBOT_SDK_ROOT}/include
  ${MOTOR_SDK_GEN_DIR}
  ${UNITREE_ROOT}/include
  ${UNITREE_ROOT}/thirdparty/include
  ${UNITREE_ROOT}/thirdparty/include/ddscxx
)

target_link_libraries(dds_monitor_support_unitree_sdk PRIVATE
  ${UNITREE_ROOT}/lib/${CMAKE_SYSTEM_PROCESSOR}/libunitree_sdk2.a
  ${UNITREE_ROOT}/thirdparty/lib/${CMAKE_SYSTEM_PROCESSOR}/libddsc.so
  ${UNITREE_ROOT}/thirdparty/lib/${CMAKE_SYSTEM_PROCESSOR}/libddscxx.so
)
