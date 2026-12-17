cmake_minimum_required(VERSION 3.20)

project(vexpi
    VERSION 0.1.0
    DESCRIPTION "Raspberry Pi 5 sensor co-processor for a VEX V5 robot"
    LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Always emit compile_commands.json so clangd / the VS Code C++ extension can
# find the DepthAI and OpenCV headers without hardcoded paths.
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "" FORCE)
endif()

# The vision half needs DepthAI and OpenCV; the odometry half needs neither.
# Turn this on when building the optional camera programs.
option(VEXPI_BUILD_VISION "Build the OAK-D Lite vision library and apps" OFF)

# ---------------------------------------------------------------------------
# vexpi_core -- serial I/O, commands, packet formats, OTOS and TF-Luna
# ---------------------------------------------------------------------------
find_package(Threads REQUIRED)

add_library(vexpi_core
    src/serial/serial_link.cpp
    src/serial/packet_sender.cpp
    src/commands/v5_commands.cpp
    src/protocol/command_packet.cpp
    src/protocol/vex_packet.cpp
    src/otos/otos.cpp
    src/otos/otos_stream.cpp
    src/tfluna/tfluna.cpp
    src/tfluna/tfluna_stream.cpp)

target_include_directories(vexpi_core PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)

target_link_libraries(vexpi_core PUBLIC Threads::Threads)

# ---------------------------------------------------------------------------
# vexpi_vision -- OAK-D Lite pipeline and red target tracking
# ---------------------------------------------------------------------------
if(VEXPI_BUILD_VISION)
    find_package(OpenCV REQUIRED)
    find_package(depthai CONFIG REQUIRED)

    add_library(vexpi_vision
        src/vision/oak_camera.cpp
        src/vision/red_target_tracker.cpp)

    target_include_directories(vexpi_vision PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        ${OpenCV_INCLUDE_DIRS})

    target_link_libraries(vexpi_vision PUBLIC
        vexpi_core
        depthai::opencv
        ${OpenCV_LIBS})
endif()

# ---------------------------------------------------------------------------
# Applications
# ---------------------------------------------------------------------------
add_executable(vexpi apps/main.cpp)
target_link_libraries(vexpi PRIVATE vexpi_core)

add_executable(vexpi_serial_diag apps/serial_diag.cpp)
target_link_libraries(vexpi_serial_diag PRIVATE vexpi_core)

add_executable(luna-test apps/tfluna_diag.cpp)
target_link_libraries(luna-test PRIVATE vexpi_core)

if(VEXPI_BUILD_VISION)
    add_executable(red_tracker apps/vision/red_tracker.cpp)
    target_link_libraries(red_tracker PRIVATE vexpi_vision)

    add_executable(depth_center_demo apps/vision/depth_center_demo.cpp)
    target_link_libraries(depth_center_demo PRIVATE vexpi_vision)
endif()

# These tests run without sensors or a camera.
include(CTest)
if(BUILD_TESTING)
    add_executable(vexpi_packet_test tests/protocol/packet_test.cpp src/protocol/vex_packet.cpp)
    target_include_directories(vexpi_packet_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
    add_test(NAME packet_format COMMAND vexpi_packet_test)
    add_executable(vexpi_serial_test tests/serial/recovery_test.cpp)
    target_link_libraries(vexpi_serial_test PRIVATE vexpi_core)
    add_test(NAME serial_recovery COMMAND vexpi_serial_test)
    add_executable(vexpi_serial_commands_test tests/serial/commands_test.cpp src/serial/serial_link.cpp)
    target_link_libraries(vexpi_serial_commands_test PRIVATE vexpi_core)
    # Wrap the serial write syscall to force short ACK writes on the pseudo-terminal.
    target_link_options(vexpi_serial_commands_test PRIVATE "LINKER:--wrap=write")
    add_test(NAME serial_commands COMMAND vexpi_serial_commands_test)
    set_tests_properties(serial_recovery serial_commands PROPERTIES TIMEOUT 10)
    add_executable(vexpi_otos_test tests/otos/otos_test.cpp
        src/otos/otos.cpp src/otos/otos_stream.cpp)
    target_link_libraries(vexpi_otos_test PRIVATE vexpi_core)
    # Link the driver into the test directly so ioctl wrapping also works when
    # vexpi_core is built as a shared library.
    target_link_options(vexpi_otos_test PRIVATE "LINKER:--wrap=ioctl")
    add_test(NAME otos_driver COMMAND vexpi_otos_test)
    set_tests_properties(otos_driver PROPERTIES TIMEOUT 15)
    add_executable(vexpi_tfluna_test tests/tfluna/tfluna_test.cpp)
    target_link_libraries(vexpi_tfluna_test PRIVATE vexpi_core)
    add_test(NAME tfluna_driver COMMAND vexpi_tfluna_test)
    set_tests_properties(tfluna_driver PROPERTIES TIMEOUT 10)
endif()
