cmake_minimum_required(VERSION 3.20)
project(lyenbot_sdk LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

option(MOTOR_SDK_ENABLE_DDS "Enable Cyclone DDS C++ integration" ON)
option(MOTOR_SDK_ENABLE_IDL_GEN "Generate DDS types from IDL" ON)
option(MOTOR_SDK_USE_ROS2_TYPES "Use external DDS types instead of local IDL" OFF)

set(MOTOR_SDK_IDL ${CMAKE_CURRENT_SOURCE_DIR}/idl/lyenbot_lowlevel.idl)
set(MOTOR_SDK_GEN_DIR ${CMAKE_CURRENT_BINARY_DIR}/dds_gen)

if(MOTOR_SDK_ENABLE_DDS)
  find_package(CycloneDDS-CXX REQUIRED)
  if(MOTOR_SDK_USE_ROS2_TYPES)
    if(NOT DEFINED MOTOR_SDK_DDS_GEN_DIR)
      message(FATAL_ERROR "MOTOR_SDK_DDS_GEN_DIR must be set when MOTOR_SDK_USE_ROS2_TYPES=ON")
    endif()
  elseif(MOTOR_SDK_ENABLE_IDL_GEN)
    find_program(MOTOR_SDK_IDLC idlc)
    if(NOT MOTOR_SDK_IDLC)
      message(FATAL_ERROR "idlc not found; install Cyclone DDS idlc or disable MOTOR_SDK_ENABLE_IDL_GEN")
    endif()
    get_filename_component(MOTOR_SDK_IDL_LIB_DIR "${CycloneDDS-CXX_DIR}/../.." ABSOLUTE)
    add_custom_command(
      OUTPUT ${MOTOR_SDK_GEN_DIR}/lyenbot_lowlevel.hpp ${MOTOR_SDK_GEN_DIR}/lyenbot_lowlevel.cpp
      COMMAND ${CMAKE_COMMAND} -E make_directory ${MOTOR_SDK_GEN_DIR}
      COMMAND ${CMAKE_COMMAND} -E env "LD_LIBRARY_PATH=${MOTOR_SDK_IDL_LIB_DIR}:$ENV{LD_LIBRARY_PATH}"
              ${CMAKE_COMMAND} -E chdir ${MOTOR_SDK_GEN_DIR}
              ${MOTOR_SDK_IDLC} -l cxx ${MOTOR_SDK_IDL}
      DEPENDS ${MOTOR_SDK_IDL}
      COMMENT "Generating DDS types from lyenbot_lowlevel.idl"
      VERBATIM
    )
    add_library(lyenbot_sdk_idl ${MOTOR_SDK_GEN_DIR}/lyenbot_lowlevel.cpp)
    target_include_directories(lyenbot_sdk_idl PUBLIC ${MOTOR_SDK_GEN_DIR})
    target_link_libraries(lyenbot_sdk_idl PUBLIC CycloneDDS-CXX::ddscxx)
  else()
    message(FATAL_ERROR "MOTOR_SDK_ENABLE_IDL_GEN is OFF but no pre-generated sources are provided")
  endif()
endif()

find_package(yaml-cpp REQUIRED)
find_package(Threads REQUIRED)

add_library(lyenbot_sdk_core
  src/config.cpp
  src/shared_data.cpp
  src/crc32_unitree.cpp
  src/dds/dds_io.cpp
  src/motor/ankle_kinematics.cpp
  src/motor/can_protocol.cpp
  src/motor/can_io.cpp
  src/motor/motor_runtime.cpp
  src/imu/imu_io.cpp
  src/imu/imu_runtime.cpp
  src/imu/hipnuc/hipnuc_dec.c
)

target_include_directories(lyenbot_sdk_core
  PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_link_libraries(lyenbot_sdk_core
  PUBLIC
    yaml-cpp
    Threads::Threads
)

if(MOTOR_SDK_ENABLE_DDS)
  if(MOTOR_SDK_USE_ROS2_TYPES)
    target_include_directories(lyenbot_sdk_core PUBLIC ${MOTOR_SDK_DDS_GEN_DIR})
    target_sources(lyenbot_sdk_core PRIVATE ${MOTOR_SDK_DDS_GEN_DIR}/lyenbot.cpp)
    target_link_libraries(lyenbot_sdk_core PUBLIC CycloneDDS-CXX::ddscxx)
    target_compile_definitions(lyenbot_sdk_core PUBLIC MOTOR_SDK_USE_ROS2_TYPES=1)
  else()
    target_link_libraries(lyenbot_sdk_core PUBLIC lyenbot_sdk_idl CycloneDDS-CXX::ddscxx)
  endif()
  target_compile_definitions(lyenbot_sdk_core PUBLIC MOTOR_SDK_ENABLE_DDS=1)
else()
  target_compile_definitions(lyenbot_sdk_core PUBLIC MOTOR_SDK_ENABLE_DDS=0)
endif()

add_executable(lyenbot_sdk_server
  src/main.cpp
)

target_link_libraries(lyenbot_sdk_server PRIVATE lyenbot_sdk_core)

# DDS C++ examples
if(MOTOR_SDK_ENABLE_DDS)
  add_executable(dds_state_subscriber
    example/dds_cpp/state_subscriber.cpp
  )
  target_link_libraries(dds_state_subscriber PRIVATE lyenbot_sdk_core)
  target_include_directories(dds_state_subscriber PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
  # Set RPATH to ensure correct CycloneDDS libraries are used
  set_target_properties(dds_state_subscriber PROPERTIES
    INSTALL_RPATH "${CMAKE_INSTALL_PREFIX}/lib:$ENV{HOME}/.local/lyenbot_deps/lib"
    BUILD_WITH_INSTALL_RPATH TRUE
  )

  add_executable(dds_cmd_publisher
    example/dds_cpp/cmd_keyboard_publisher.cpp
  )
  target_link_libraries(dds_cmd_publisher PRIVATE lyenbot_sdk_core)
  target_include_directories(dds_cmd_publisher PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
  # Set RPATH to ensure correct CycloneDDS libraries are used
  set_target_properties(dds_cmd_publisher PROPERTIES
    INSTALL_RPATH "${CMAKE_INSTALL_PREFIX}/lib:$ENV{HOME}/.local/lyenbot_deps/lib"
    BUILD_WITH_INSTALL_RPATH TRUE
  )
endif()
