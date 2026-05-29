cmake_minimum_required(VERSION 3.19)
project(StiffnessTest LANGUAGES CXX)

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
    experiment/DataRecorder.cpp
    experiment/DataRecorder.h
    experiment/ConfigManager.cpp
    experiment/ConfigManager.h
    app.rc
)

qt_add_resources(StiffnessTest "resources"
    PREFIX "/new/prefix1"
    FILES
        logo.png
        logo.ico
)

target_link_libraries(StiffnessTest
    PRIVATE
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
