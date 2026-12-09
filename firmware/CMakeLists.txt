cmake_minimum_required(VERSION 3.16)
project(weeder_firmware CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
add_compile_options(-Wall -Wextra -Wno-unused-parameter)

# portable control core: the same sources are compiled into the ESP32 sketch (platform/esp32)
add_library(weeder_core STATIC core/json.cpp core/kinematics.cpp core/motion.cpp core/robot.cpp)
target_include_directories(weeder_core PUBLIC core)

# software-in-the-loop: core + UDP lockstep to the simulator + WebSocket/HTTP server for the phone app
add_executable(weeder_sitl sitl/main.cpp sitl/net.cpp)
target_link_libraries(weeder_sitl weeder_core)

enable_testing()
add_executable(test_core tests/test_core.cpp)
target_link_libraries(test_core weeder_core)
add_test(NAME core COMMAND test_core)
