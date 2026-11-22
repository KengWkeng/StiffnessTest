cmake_minimum_required(VERSION 3.19)
project(modbus_displacement_tests LANGUAGES CXX)
find_package(Qt6 6.5 REQUIRED COMPONENTS Core SerialBus Test)
set(CMAKE_AUTOMOC ON)
get_filename_component(ROOT ../.. ABSOLUTE)
add_executable(test_modbus_displacement test_modbus_displacement.cpp
    ${ROOT}/devices/ModbusDisplacementSensor.cpp ${ROOT}/devices/ModbusDisplacementSensor.h
    ${ROOT}/devices/IDisplacementSensor.h
    ${ROOT}/hal/ModbusRtuAdapter.cpp ${ROOT}/hal/ModbusRtuAdapter.h
    ${ROOT}/experiment/ConfigManager.cpp ${ROOT}/experiment/ConfigManager.h)
target_compile_features(test_modbus_displacement PRIVATE cxx_std_17)
target_include_directories(test_modbus_displacement PRIVATE ${ROOT})
target_compile_definitions(test_modbus_displacement PRIVATE TEST_SOURCE_ROOT="${ROOT}")
target_link_libraries(test_modbus_displacement PRIVATE Qt6::Core Qt6::SerialBus Qt6::Test)
option(MODBUS_TEST_UBSAN "Enable undefined-behaviour sanitizer for this independent test only" OFF)
if(MODBUS_TEST_UBSAN)
  target_compile_options(test_modbus_displacement PRIVATE -fsanitize=undefined -fno-sanitize-recover=all)
  target_link_options(test_modbus_displacement PRIVATE -fsanitize=undefined -fno-sanitize-recover=all)
endif()
enable_testing()
add_test(NAME modbus_displacement_offline COMMAND test_modbus_displacement)
