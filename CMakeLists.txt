cmake_minimum_required(VERSION 3.19)
project(StiffnessTest LANGUAGES C CXX)

find_package(Qt6 REQUIRED COMPONENTS Core Widgets SerialBus Charts Test)

add_library(stiffness_core STATIC
    ethercat/cia402.cpp
    ethercat/trajectory.cpp
    ethercat/app_config.cpp
    ethercat/cycle_core.cpp
    ethercat/session_log.cpp
)
target_include_directories(stiffness_core PUBLIC ${CMAKE_SOURCE_DIR})
target_link_libraries(stiffness_core PUBLIC Qt::Core)
target_compile_features(stiffness_core PUBLIC cxx_std_17)

add_executable(stiffness_core_tests tests/test_core.cpp)
target_link_libraries(stiffness_core_tests PRIVATE stiffness_core Qt::Core)
if(UNIX AND NOT APPLE)
    target_link_libraries(stiffness_core_tests PRIVATE pthread)
endif()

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
    devices/ILoadCell.h
    devices/IDisplacementSensor.h
    devices/ModbusDisplacementSensor.cpp
    devices/ModbusDisplacementSensor.h
    experiment/MotorCoordinator.cpp
    experiment/MotorCoordinator.h
    experiment/ExperimentRunner.cpp
    experiment/ExperimentRunner.h
    experiment/DataRecorder.cpp
    experiment/DataRecorder.h
    experiment/ConfigManager.cpp
    experiment/ConfigManager.h
    ethercat/EthercatCycle.cpp
    ethercat/EthercatCycle.h
    ethercat/igh_session.cpp
    ethercat/igh_session.h
    devices/EthercatAxis.cpp
    devices/EthercatAxis.h
    devices/EthercatLinearAxis.cpp
    devices/EthercatLinearAxis.h
    devices/EthercatLoadCell.cpp
    devices/EthercatLoadCell.h
)
if(WIN32 AND EXISTS "${CMAKE_SOURCE_DIR}/app.rc")
    target_sources(StiffnessTest PRIVATE app.rc)
endif()

qt_add_resources(StiffnessTest "resources"
    PREFIX "/new/prefix1"
    FILES
        logo.png
        logo.ico
)

target_link_libraries(StiffnessTest
    PRIVATE
        stiffness_core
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

option(STIFFNESS_IGH "用 IgH 1.6 头文件编译真实主站路径" OFF)
set(IGH_INCLUDE_DIR "" CACHE PATH "ecrt.h 所在目录")
if(STIFFNESS_IGH)
    if(NOT IGH_INCLUDE_DIR)
        message(FATAL_ERROR "STIFFNESS_IGH 需要 IGH_INCLUDE_DIR")
    endif()
    target_compile_definitions(StiffnessTest PRIVATE STIFFNESS_HAVE_IGH)
    target_include_directories(StiffnessTest PRIVATE ${IGH_INCLUDE_DIR})
    target_link_libraries(StiffnessTest PRIVATE ethercat)

    add_executable(stiffness_hw_nonmotion tests/hw_nonmotion.cpp ethercat/igh_session.cpp)
    target_compile_definitions(stiffness_hw_nonmotion PRIVATE STIFFNESS_HAVE_IGH)
    target_include_directories(stiffness_hw_nonmotion PRIVATE ${CMAKE_SOURCE_DIR} ${IGH_INCLUDE_DIR})
    target_link_libraries(stiffness_hw_nonmotion PRIVATE stiffness_core Qt::Core ethercat)
    if(UNIX AND NOT APPLE)
        target_link_libraries(stiffness_hw_nonmotion PRIVATE pthread)
    endif()

    qt_add_executable(stiffness_gui_igh_tests
        tests/test_gui_igh_lifecycle.cpp
        mainwindow.cpp
        mainwindow.h
        mainwindow.ui
        hal/ModbusRtuAdapter.cpp
        devices/ModbusDisplacementSensor.cpp
        experiment/MotorCoordinator.cpp
        experiment/ExperimentRunner.cpp
        experiment/DataRecorder.cpp
        experiment/ConfigManager.cpp
        ethercat/EthercatCycle.cpp
        ethercat/igh_session.cpp
        devices/EthercatAxis.cpp
        devices/EthercatLinearAxis.cpp
        devices/EthercatLoadCell.cpp
        devices/IMotor.h
        devices/ILoadCell.h
        devices/IDisplacementSensor.h
    )
    target_compile_definitions(stiffness_gui_igh_tests PRIVATE STIFFNESS_HAVE_IGH)
    target_include_directories(stiffness_gui_igh_tests PRIVATE ${CMAKE_SOURCE_DIR} ${IGH_INCLUDE_DIR})
    target_link_libraries(stiffness_gui_igh_tests PRIVATE stiffness_core Qt::Core Qt::Widgets Qt::SerialBus Qt::Charts Qt::Test ethercat)
    if(UNIX AND NOT APPLE)
        target_link_libraries(stiffness_gui_igh_tests PRIVATE pthread)
    endif()
endif()

if(Qt6_VERSION VERSION_GREATER_EQUAL "6.5.0")
    qt_generate_deploy_app_script(
        TARGET StiffnessTest
        OUTPUT_SCRIPT deploy_script
        NO_UNSUPPORTED_PLATFORM_ERROR
    )
    install(SCRIPT ${deploy_script})
endif()

add_executable(stiffness_session_tests tests/test_session_sim.cpp
    ethercat/EthercatCycle.cpp
    ethercat/igh_session.cpp
    devices/EthercatAxis.cpp
    devices/EthercatLinearAxis.cpp
    devices/IMotor.h
    devices/ILoadCell.h
    devices/IDisplacementSensor.h
)
target_include_directories(stiffness_session_tests PRIVATE ${CMAKE_SOURCE_DIR})
target_link_libraries(stiffness_session_tests PRIVATE stiffness_core Qt::Core)
# 刻意不定义 STIFFNESS_HAVE_IGH，走模拟域，避免单测占用真实主站。
if(UNIX AND NOT APPLE)
    target_link_libraries(stiffness_session_tests PRIVATE pthread)
endif()


qt_add_executable(stiffness_gui_tests
    tests/test_gui_offline.cpp
    mainwindow.cpp
    mainwindow.h
    mainwindow.ui
    hal/ModbusRtuAdapter.cpp
    devices/ModbusDisplacementSensor.cpp
    experiment/MotorCoordinator.cpp
    experiment/ExperimentRunner.cpp
    experiment/DataRecorder.cpp
    experiment/ConfigManager.cpp
    ethercat/EthercatCycle.cpp
    ethercat/igh_session.cpp
    devices/EthercatAxis.cpp
    devices/EthercatLinearAxis.cpp
    devices/EthercatLoadCell.cpp
    devices/IMotor.h
    devices/ILoadCell.h
    devices/IDisplacementSensor.h
)
target_include_directories(stiffness_gui_tests PRIVATE ${CMAKE_SOURCE_DIR})
target_link_libraries(stiffness_gui_tests PRIVATE stiffness_core Qt::Core Qt::Widgets Qt::SerialBus Qt::Charts Qt::Test)
# 不定义 STIFFNESS_HAVE_IGH，走模拟域，覆盖真实 MainWindow 事件循环。
if(UNIX AND NOT APPLE)
    target_link_libraries(stiffness_gui_tests PRIVATE pthread)
endif()
