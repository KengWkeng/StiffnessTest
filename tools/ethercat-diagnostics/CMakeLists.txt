cmake_minimum_required(VERSION 3.19)
project(EthercatDiagnostics VERSION 0.1 LANGUAGES CXX)

# 附加工具独立构建，不侵入刚度测试程序的目标、资源或主窗口。
find_package(Qt6 6.5 REQUIRED COMPONENTS Core Widgets)
set(CMAKE_AUTOMOC ON)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
get_filename_component(PROJECT_SOURCE_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../.." ABSOLUTE)

add_library(ethercat_diagnostic_core STATIC
    diagnostics/RawDiagnostic.cpp diagnostics/RawDiagnostic.h
    diagnostics/DiagnosticController.cpp diagnostics/DiagnosticController.h
    diagnostics/DiagnosticWorker.cpp diagnostics/DiagnosticWorker.h
    config/ConfigurationDocument.cpp config/ConfigurationDocument.h)
target_include_directories(ethercat_diagnostic_core PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}" "${PROJECT_SOURCE_ROOT}")
target_link_libraries(ethercat_diagnostic_core PUBLIC Qt6::Core)

add_executable(EthercatDiagnostics main.cpp
    ui/DiagnosticWindow.cpp ui/DiagnosticWindow.h
    ui/ConfigurationPage.cpp ui/ConfigurationPage.h
    ui/LogWindow.cpp ui/LogWindow.h)
target_link_libraries(EthercatDiagnostics PRIVATE ethercat_diagnostic_core Qt6::Widgets)

include(CTest)
if(BUILD_TESTING)
    add_executable(test_diagnostic_companion tests/test_companion.cpp)
    target_link_libraries(test_diagnostic_companion PRIVATE ethercat_diagnostic_core)
    add_test(NAME diagnostic_companion COMMAND test_diagnostic_companion
        "${PROJECT_SOURCE_ROOT}/configs/ethercat-bench-observed-readonly.json")
endif()
