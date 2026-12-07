cmake_minimum_required(VERSION 3.16)
project(hil_plant_linux VERSION 1.0.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_library(hil_core STATIC
    src/can_protocol.cpp
    src/servo_plant.cpp
    src/fault_injector.cpp
    src/socketcan_interface.cpp
    src/csv_logger.cpp
    src/cli_config.cpp
)

target_include_directories(hil_core PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_compile_options(hil_core PRIVATE
    -Wall
    -Wextra
    -Wpedantic
    -Wconversion
    -Wsign-conversion
    -Wshadow
    -Werror
)

add_executable(hil_plant
    src/main.cpp
)

target_link_libraries(hil_plant PRIVATE hil_core)
target_compile_options(hil_plant PRIVATE
    -Wall
    -Wextra
    -Wpedantic
    -Wconversion
    -Wsign-conversion
    -Wshadow
    -Werror
)

enable_testing()

add_executable(test_hil_plant
    tests/test_hil_plant.cpp
)
target_link_libraries(test_hil_plant PRIVATE hil_core)
target_compile_options(test_hil_plant PRIVATE
    -Wall
    -Wextra
    -Wpedantic
    -Wconversion
    -Wsign-conversion
    -Wshadow
    -Werror
)

add_test(NAME hil_unit_tests COMMAND test_hil_plant)
