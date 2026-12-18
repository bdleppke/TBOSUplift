cmake_minimum_required(VERSION 3.13)
project(uplift)

# Use C++17
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Set compiler flags
set(CMAKE_CXX_FLAGS_DEBUG "${CMAKE_CXX_FLAGS_DEBUG} -g -Og")
set(CMAKE_CXX_FLAGS_RELEASE "${CMAKE_CXX_FLAGS_RELEASE} -O3")

# Prefer -lpthread
set(THREADS_PREFER_PTHREAD_FLAG ON)

# Required packages
find_package(phoenix6 REQUIRED)
find_package(Threads REQUIRED)
find_package(PkgConfig REQUIRED)
# The Bluetooth code uses the sdbus-c++ 1.x API
pkg_check_modules(SDBUSCPP REQUIRED IMPORTED_TARGET sdbus-c++<2)
# GPIO of the CM4 controller board (v2 API)
pkg_check_modules(GPIOD REQUIRED IMPORTED_TARGET libgpiod>=2)

# NOTE: The units library requires either <fmt/format.h> or <iostream>, use iostream
add_definitions(-DUNIT_LIB_DISABLE_FMT -DUNIT_LIB_ENABLE_IOSTREAM)

# Add all CPP files to the executable
# Note: Users using GameController should swap out Joystick.cpp with GameController.cpp
add_executable(${PROJECT_NAME} main.cpp UpLiftBase.cpp BoardIO.cpp PositionStore.cpp)

# Specify libraries to link against
target_link_libraries(${PROJECT_NAME} phoenix6)
target_link_libraries(${PROJECT_NAME} Threads::Threads)
target_link_libraries(${PROJECT_NAME} PkgConfig::GPIOD)
target_link_libraries(${PROJECT_NAME} PkgConfig::SDBUSCPP)

# Checks of the safety logic. They run inside the compiler (static_assert), so
# the build fails if one of them is broken. Nothing is installed.
add_library(uplift_logic_tests OBJECT tests/logic_tests.cpp)
set_target_properties(uplift_logic_tests PROPERTIES CXX_STANDARD 20)
