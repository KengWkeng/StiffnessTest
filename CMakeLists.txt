cmake_minimum_required(VERSION 3.19)
project(StiffnessTest LANGUAGES CXX)

find_package(Qt6 6.5 REQUIRED COMPONENTS Core Widgets SerialBus Charts)

qt_standard_project_setup()

# 可复用运动核心：不依赖 Qt / IgH，不选定控制律，不预置未验证阈值。
# 无硬件测试仍可用 motion/Makefile 与 tests/Makefile.stiffness_bridge。
add_library(motion STATIC
    motion/src/constraints.cpp
    motion/src/csp.cpp
    motion/src/ipc.cpp
    motion/src/motion_service.cpp
    motion/src/planner.cpp
    motion/src/safety.cpp
    motion/src/simulated_axis.cpp
    motion/src/simulated_runtime.cpp
    motion/src/stiffness_adapt.cpp
    motion/src/virtual_clock.cpp
)
target_include_directories(motion PUBLIC ${CMAKE_SOURCE_DIR}/motion/include)
target_compile_features(motion PUBLIC cxx_std_17)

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
    experiment/StiffnessMotionBridge.cpp
    experiment/StiffnessMotionBridge.h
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
        motion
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
