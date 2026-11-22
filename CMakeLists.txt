cmake_minimum_required(VERSION 3.19)
project(StiffnessTest LANGUAGES C CXX)

find_package(Qt6 REQUIRED COMPONENTS Core Widgets SerialBus Charts)

add_library(stiffness_core STATIC
    ethercat/cia402.cpp
    ethercat/trajectory.cpp
    ethercat/app_config.cpp
    ethercat/cycle_core.cpp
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
endif()

if(Qt6_VERSION VERSION_GREATER_EQUAL "6.5.0")
    qt_generate_deploy_app_script(
        TARGET StiffnessTest
        OUTPUT_SCRIPT deploy_script
        NO_UNSUPPORTED_PLATFORM_ERROR
    )
    install(SCRIPT ${deploy_script})
endif()
