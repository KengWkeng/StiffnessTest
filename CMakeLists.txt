cmake_minimum_required(VERSION 3.19)
project(StiffnessTest LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
include(CTest)

find_package(Qt6 6.5 REQUIRED COMPONENTS Core Widgets SerialBus Charts)

qt_standard_project_setup()

qt_add_executable(StiffnessTest
    WIN32 MACOSX_BUNDLE
    main.cpp
    mainwindow.cpp
    mainwindow.h
    mainwindow.ui
    hal/ModbusRtuAdapter.cpp
    hal/ModbusRtuAdapter.h
    hal/ModbusTypes.h
    devices/IMotor.h
    devices/ModbusMotor.cpp
    devices/ModbusMotor.h
    devices/ILoadCell.h
    devices/ModbusLoadCell.cpp
    devices/ModbusLoadCell.h
    devices/IDisplacementSensor.h
    devices/ModbusDisplacementSensor.cpp
    devices/ModbusDisplacementSensor.h
    experiment/MotorCoordinator.cpp
    experiment/MotorCoordinator.h
    experiment/ExperimentRunner.cpp
    experiment/ExperimentRunner.h
    experiment/SimulationLogWindow.cpp
    experiment/SimulationLogWindow.h
    experiment/DataRecorder.cpp
    experiment/DataRecorder.h
    experiment/ConfigManager.cpp
    experiment/ConfigManager.h
)

# 纯算法和Qt配置桥各自成库；生产目标绝不链接附加工具。
add_subdirectory(motion)
if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
    add_subdirectory(runtime)
endif()
add_library(hardware_configuration INTERFACE)
target_include_directories(hardware_configuration INTERFACE "${CMAKE_CURRENT_SOURCE_DIR}")
target_link_libraries(hardware_configuration INTERFACE Qt6::Core)
add_library(configured_motion STATIC experiment/ConfiguredMotionPlanning.cpp experiment/ConfiguredMotionPlanning.h)
target_link_libraries(configured_motion PUBLIC hardware_configuration motion_core)
add_library(stiffness_motion_bridge STATIC experiment/StiffnessMotionBridge.cpp experiment/StiffnessMotionBridge.h)
target_link_libraries(stiffness_motion_bridge PUBLIC motion_core)
add_library(offline_motion STATIC experiment/OfflineMotionBackend.cpp experiment/OfflineMotionBackend.h)
target_link_libraries(offline_motion PUBLIC configured_motion stiffness_motion_bridge)
target_include_directories(stiffness_motion_bridge PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}" "${CMAKE_CURRENT_SOURCE_DIR}/experiment")
if(WIN32)
    target_sources(StiffnessTest PRIVATE app.rc)
endif()
add_subdirectory(tools/ethercat-diagnostics)
if(BUILD_TESTING)
    add_subdirectory(tests/config_inventory)
    add_executable(test_stiffness_motion_bridge tests/test_stiffness_motion_bridge.cpp)
    target_link_libraries(test_stiffness_motion_bridge PRIVATE stiffness_motion_bridge)
    target_include_directories(test_stiffness_motion_bridge PRIVATE motion/tests)
    add_test(NAME stiffness_motion_bridge COMMAND test_stiffness_motion_bridge)
endif()

qt_add_resources(StiffnessTest "resources"
    PREFIX "/new/prefix1"
    FILES
        logo.png
        logo.ico
)

target_link_libraries(StiffnessTest
    PRIVATE
        offline_motion
        Qt::Core
        Qt::Widgets
        Qt::SerialBus
        Qt::Charts
)

target_include_directories(StiffnessTest PRIVATE ${CMAKE_SOURCE_DIR})

install(TARGETS StiffnessTest
    BUNDLE  DESTINATION .
    RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
    LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
)

qt_generate_deploy_app_script(
    TARGET StiffnessTest
    OUTPUT_SCRIPT deploy_script
    NO_UNSUPPORTED_PLATFORM_ERROR
)
install(SCRIPT ${deploy_script})

# 实际QWidget/菜单/快捷键回归：复用生产主窗源和资源，不用Runner调用替代入口。
if(BUILD_TESTING)
    find_package(Qt6 6.5 REQUIRED COMPONENTS Test)
    get_target_property(MAINWINDOW_TEST_SOURCES StiffnessTest SOURCES)
    list(REMOVE_ITEM MAINWINDOW_TEST_SOURCES main.cpp)
    add_subdirectory(tests/modbus_displacement)
    add_executable(test_mainwindow_entry tests/test_mainwindow_entry.cpp ${MAINWINDOW_TEST_SOURCES})
    target_include_directories(test_mainwindow_entry PRIVATE ${CMAKE_SOURCE_DIR})
    target_link_libraries(test_mainwindow_entry PRIVATE offline_motion Qt6::Widgets Qt6::SerialBus Qt6::Charts Qt6::Test)
    add_test(NAME mainwindow_entry COMMAND test_mainwindow_entry
        ${CMAKE_SOURCE_DIR}/configs/TEST_SIMULATION-basic.json ${CMAKE_BINARY_DIR}/mainwindow-entry-evidence)
    set_tests_properties(mainwindow_entry PROPERTIES ENVIRONMENT "QT_QPA_PLATFORM=offscreen;QT_FATAL_WARNINGS=0" TIMEOUT 20)
endif()

if(TARGET runtime_client)
    target_link_libraries(StiffnessTest PRIVATE runtime_client)
    target_compile_definitions(StiffnessTest PRIVATE BENCH_HAS_RUNTIME)
    if(TARGET test_mainwindow_entry)
        target_link_libraries(test_mainwindow_entry PRIVATE runtime_client)
        target_compile_definitions(test_mainwindow_entry PRIVATE BENCH_HAS_RUNTIME)
        add_test(NAME mainwindow_remote_entry COMMAND test_mainwindow_entry
            ${CMAKE_SOURCE_DIR}/configs/TEST_SIMULATION-basic.json ${CMAKE_BINARY_DIR}/mainwindow-remote-evidence
            $<TARGET_FILE:ethercat-runtime> ${CMAKE_SOURCE_DIR}/runtime/configs/fake.json)
        set_tests_properties(mainwindow_remote_entry PROPERTIES ENVIRONMENT "QT_QPA_PLATFORM=offscreen;QT_FATAL_WARNINGS=0" TIMEOUT 25)
    endif()
endif()
