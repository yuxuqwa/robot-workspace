cmake_minimum_required(VERSION 3.20)
project(lyenbot_sdk_port_unitree LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

set(UNITREE_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../unitree_sdk2/")
set(MUJOCO_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../unitree_mujoco/simulate")
set(DEPLOY_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../unitree_rl_lab/deploy")

set(MOTOR_SDK_GEN_DIR ${CMAKE_CURRENT_SOURCE_DIR}/dds_gen)

find_package(Boost REQUIRED COMPONENTS program_options)
find_package(yaml-cpp REQUIRED)
find_package(Threads REQUIRED)


###############################################################
add_library(sdk_core_support_unitree_sdk  STATIC
  ${CMAKE_CURRENT_SOURCE_DIR}/../src/config.cpp
  ${CMAKE_CURRENT_SOURCE_DIR}/../src/motor/can_protocol.cpp
  ${CMAKE_CURRENT_SOURCE_DIR}/../src/motor/can_io.cpp
  ${CMAKE_CURRENT_SOURCE_DIR}/../src/motor/motor_runtime.cpp
  ${CMAKE_CURRENT_SOURCE_DIR}/../src/motor/ankle_kinematics.cpp
  ${CMAKE_CURRENT_SOURCE_DIR}/../src/shared_data.cpp
  ${CMAKE_CURRENT_SOURCE_DIR}/../src/imu/imu_runtime.cpp
  ${CMAKE_CURRENT_SOURCE_DIR}/../src/imu/imu_io.cpp
  ${CMAKE_CURRENT_SOURCE_DIR}/../src/imu/hipnuc/hipnuc_dec.c

  ${CMAKE_CURRENT_SOURCE_DIR}/src/dds/dds_io.cpp

  ${MUJOCO_ROOT}/src/joystick/joystick.cc
)

target_include_directories(sdk_core_support_unitree_sdk
  PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/../include
    ${CMAKE_CURRENT_SOURCE_DIR}/dds_gen
    ${UNITREE_ROOT}/include
    ${UNITREE_ROOT}/thirdparty/include
    ${UNITREE_ROOT}/thirdparty/include/ddscxx
    ${MUJOCO_ROOT}/src/
    ${DEPLOY_ROOT}/include
)

if(tf2_FOUND)
  target_link_libraries(lyenbot_sdk_core PUBLIC tf2::tf2)
endif()

target_compile_definitions(sdk_core_support_unitree_sdk PRIVATE
    UNITREE_SUPPORT          # lyenbotlegs
)

if (BUILD_OPTIONAL_MODULES)
## dds_state_subscriber
add_executable(dds_state_subscriber_support_unitree_sdk
  ${CMAKE_CURRENT_SOURCE_DIR}/example/state_subscriber.cpp
)
target_link_libraries(dds_state_subscriber_support_unitree_sdk PRIVATE
    sdk_core_support_unitree_sdk
    libboost_program_options.a
    fmt
)

target_include_directories(dds_state_subscriber_support_unitree_sdk PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/example/
  ${CMAKE_CURRENT_SOURCE_DIR}/../include)
# Set RPATH to ensure correct CycloneDDS libraries are used

## dds_cmd_subscriber
add_executable(dds_cmd_subscriber_support_unitree_sdk
  ${CMAKE_CURRENT_SOURCE_DIR}/example/cmd_subscriber.cpp
)
target_link_libraries(dds_cmd_subscriber_support_unitree_sdk PRIVATE sdk_core_support_unitree_sdk
    libboost_program_options.a
    fmt
)
target_include_directories(dds_cmd_subscriber_support_unitree_sdk PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/example/
  ${CMAKE_CURRENT_SOURCE_DIR}/../include)
# Set RPATH to ensure correct CycloneDDS libraries are used


## dds_cmd_publisher
add_executable(dds_cmd_publisher_support_unitree_sdk
  ${CMAKE_CURRENT_SOURCE_DIR}/example/cmd_keyboard_publisher.cpp
)
target_link_libraries(dds_cmd_publisher_support_unitree_sdk PRIVATE sdk_core_support_unitree_sdk
    libboost_program_options.a
    fmt
)
target_include_directories(dds_cmd_publisher_support_unitree_sdk PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/example/
  ${CMAKE_CURRENT_SOURCE_DIR}/../include)

endif()  ## BUILD_OPTIONAL_MODULES

#>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>
## lyenbot_sdk_server
add_executable(lyenbot_sdk_server_support_unitree_sdk
  ${CMAKE_CURRENT_SOURCE_DIR}/../src/main.cpp
)

target_link_libraries(lyenbot_sdk_server_support_unitree_sdk PRIVATE
  sdk_core_support_unitree_sdk
  fmt
  yaml-cpp
  Threads::Threads
  ${UNITREE_ROOT}/lib/${CMAKE_SYSTEM_PROCESSOR}/libunitree_sdk2.a
  ${UNITREE_ROOT}/thirdparty/lib/${CMAKE_SYSTEM_PROCESSOR}/libddsc.so
  ${UNITREE_ROOT}/thirdparty/lib/${CMAKE_SYSTEM_PROCESSOR}/libddscxx.so
)

target_compile_definitions(lyenbot_sdk_server_support_unitree_sdk PRIVATE
    UNITREE_SUPPORT          # lyenbotlegs
)


add_executable(control_support_unitree_sdk
  ${CMAKE_CURRENT_SOURCE_DIR}/example/control_state.cpp
)
target_link_libraries(control_support_unitree_sdk PRIVATE sdk_core_support_unitree_sdk
    libboost_program_options.a
    fmt
  yaml-cpp
  Threads::Threads
  ${UNITREE_ROOT}/lib/${CMAKE_SYSTEM_PROCESSOR}/libunitree_sdk2.a
  ${UNITREE_ROOT}/thirdparty/lib/${CMAKE_SYSTEM_PROCESSOR}/libddsc.so
  ${UNITREE_ROOT}/thirdparty/lib/${CMAKE_SYSTEM_PROCESSOR}/libddscxx.so
)
target_include_directories(control_support_unitree_sdk PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/example/
  ${CMAKE_CURRENT_SOURCE_DIR}/../include)

