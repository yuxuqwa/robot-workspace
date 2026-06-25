cmake_minimum_required(VERSION 3.16)
project(unitree_mujoco)

if (CMAKE_BUILD_TYPE MATCHES "Debug")
  message("Debug mode")
  set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -std=c++17 -g -O0 -fPIC")
else()
  message("Release mode")
  set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -std=c++17 -O3 -DNDEBUG -fPIC")
endif()

#list(APPEND CMAKE_PREFIX_PATH "/opt/unitree_robotics/lib/cmake")

set(UNITREE_ROOT "${PROJECT_SOURCE_DIR}/../../unitree_sdk2/")


#find_package(unitree_sdk2 REQUIRED)
find_package(Boost REQUIRED COMPONENTS program_options)


include_directories(
  ${UNITREE_ROOT}/include
  ${UNITREE_ROOT}/thirdparty/include
  ${UNITREE_ROOT}/thirdparty/include/ddscxx
  mujoco/include
  mujoco/simulate
  src/lodepng
)
link_directories(${CMAKE_SOURCE_DIR}/mujoco/lib)

foreach(dir ${CMAKE_LINK_DIRECTORIES})
    message(STATUS "Link directory: ${dir}")
endforeach()

file(GLOB SIM_SRC
  src/joystick/joystick.cc

  # exclude mujoco/simulate/main.cc
  mujoco/simulate/glfw_*.cc
  mujoco/simulate/platform_*.cc
  mujoco/simulate/simulate.cc
  src/lodepng/lodepng.cpp
)

link_libraries(

  ${UNITREE_ROOT}/lib/${CMAKE_SYSTEM_PROCESSOR}/libunitree_sdk2.a
  ${UNITREE_ROOT}/thirdparty/lib/${CMAKE_SYSTEM_PROCESSOR}/libddsc.so
  ${UNITREE_ROOT}/thirdparty/lib/${CMAKE_SYSTEM_PROCESSOR}/libddscxx.so

  pthread
  mujoco
  glfw
  yaml-cpp

  boost_program_options
  fmt
)

add_executable(unitree_mujoco ${SIM_SRC} src/main.cc)

add_executable(jstest src/joystick/jstest.cc src/joystick/joystick.cc)
