cmake_minimum_required(VERSION 3.19)
project(config_inventory_tests LANGUAGES CXX)
find_package(Qt6 6.5 REQUIRED COMPONENTS Core SerialBus)
set(CMAKE_AUTOMOC ON)
add_executable(test_hardware_inventory test_hardware_inventory.cpp ../../experiment/ConfigManager.cpp ../../experiment/ConfigManager.h)
target_include_directories(test_hardware_inventory PRIVATE ../..)
target_compile_features(test_hardware_inventory PRIVATE cxx_std_17)
target_link_libraries(test_hardware_inventory PRIVATE Qt6::Core)
enable_testing()
add_test(NAME hardware_inventory COMMAND test_hardware_inventory ${CMAKE_CURRENT_SOURCE_DIR}/../../configs/ethercat-bench-readonly.json)

# 不连接任何总线：用空适配器确认只读配置在入口即拒绝初始化和运动命令。
file(GLOB MOTION_SOURCES CONFIGURE_DEPENDS ../../motion/src/*.cpp)
add_executable(test_readonly_runner test_readonly_runner.cpp
    ../../experiment/ConfigManager.cpp ../../experiment/ConfigManager.h
    ../../experiment/ExperimentRunner.cpp ../../experiment/ExperimentRunner.h
    ../../experiment/StiffnessMotionBridge.cpp ../../experiment/StiffnessMotionBridge.h
    ../../experiment/DataRecorder.cpp ../../experiment/DataRecorder.h
    ../../experiment/MotorCoordinator.cpp ../../experiment/MotorCoordinator.h
    ../../hal/ModbusRtuAdapter.cpp ../../hal/ModbusRtuAdapter.h
    ../../devices/ModbusMotor.cpp ../../devices/ModbusMotor.h ../../devices/IMotor.h
    ../../devices/ModbusLoadCell.cpp ../../devices/ModbusLoadCell.h ../../devices/ILoadCell.h
    ../../devices/ModbusDisplacementSensor.cpp ../../devices/ModbusDisplacementSensor.h ../../devices/IDisplacementSensor.h
    ../../experiment/ConfiguredMotionPlanning.cpp
    ${MOTION_SOURCES})
target_include_directories(test_readonly_runner PRIVATE ../.. ../../motion/include)
target_compile_features(test_readonly_runner PRIVATE cxx_std_17)
target_link_libraries(test_readonly_runner PRIVATE Qt6::Core Qt6::SerialBus)
add_test(NAME readonly_runner COMMAND test_readonly_runner ${CMAKE_CURRENT_SOURCE_DIR}/../../configs/ethercat-bench-readonly.json)

add_executable(test_hardware_readiness test_hardware_readiness.cpp)
target_include_directories(test_hardware_readiness PRIVATE ../..)
target_compile_features(test_hardware_readiness PRIVATE cxx_std_17)
target_link_libraries(test_hardware_readiness PRIVATE Qt6::Core)
add_test(NAME hardware_readiness COMMAND test_hardware_readiness ${CMAKE_CURRENT_SOURCE_DIR}/../../configs/ethercat-bench-readonly.json)

add_test(NAME observed_hardware_readiness COMMAND test_hardware_readiness ${CMAKE_CURRENT_SOURCE_DIR}/../../configs/ethercat-bench-observed-readonly.json)
add_test(NAME observed_readonly_runner COMMAND test_readonly_runner ${CMAKE_CURRENT_SOURCE_DIR}/../../configs/ethercat-bench-observed-readonly.json)

add_executable(test_diagnostic test_diagnostic.cpp ../../tools/ethercat-diagnostics/diagnostics/RawDiagnostic.cpp)
target_include_directories(test_diagnostic PRIVATE ../..)
target_compile_features(test_diagnostic PRIVATE cxx_std_17)
target_link_libraries(test_diagnostic PRIVATE Qt6::Core)
add_test(NAME diagnostic COMMAND test_diagnostic ${CMAKE_CURRENT_SOURCE_DIR}/../../configs/ethercat-bench-observed-readonly.json)
add_executable(test_planning_config ../../experiment/ConfiguredMotionPlanning.cpp test_planning_config.cpp ../../experiment/ConfigManager.cpp ../../experiment/ConfigManager.h ../../motion/src/planner.cpp)
target_include_directories(test_planning_config PRIVATE ../.. ../../motion/include)
target_compile_features(test_planning_config PRIVATE cxx_std_17)
target_link_libraries(test_planning_config PRIVATE Qt6::Core)
add_test(NAME planning_config COMMAND test_planning_config ${CMAKE_CURRENT_SOURCE_DIR}/../../configs/ethercat-bench-observed-readonly.json)
