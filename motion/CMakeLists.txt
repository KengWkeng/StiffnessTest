# 纯C++17运动核心：不依赖Qt/IgH，不在本target内创建真实设备。
add_library(motion_core STATIC
    src/planner.cpp src/ipc.cpp src/virtual_clock.cpp src/simulated_axis.cpp
    src/constraints.cpp src/safety.cpp src/csp.cpp src/motion_service.cpp
    src/stiffness_adapt.cpp src/simulated_runtime.cpp)
set_target_properties(motion_core PROPERTIES AUTOMOC OFF AUTOUIC OFF AUTORCC OFF)
target_include_directories(motion_core PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include")
target_compile_features(motion_core PUBLIC cxx_std_17)
if(BUILD_TESTING)
    foreach(name admission_capacity command_lifecycle planners csp_proxy constraints ipc_expiry virtual_cycle stiffness_facade)
        add_executable(test_motion_${name} tests/test_${name}.cpp)
        set_target_properties(test_motion_${name} PROPERTIES AUTOMOC OFF AUTOUIC OFF AUTORCC OFF)
        target_link_libraries(test_motion_${name} PRIVATE motion_core)
        add_test(NAME motion_${name} COMMAND test_motion_${name})
    endforeach()
endif()
