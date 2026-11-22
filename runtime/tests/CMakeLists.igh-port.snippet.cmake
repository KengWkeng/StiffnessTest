# 仅供负责人合并到 runtime/CMakeLists.txt，本切片不修改仓库 CMake。
# 编译 IgH 适配契约，不启用真实总线，也不链接 libethercat 来跑测试。

option(BENCH_BUILD_IGH_ADAPTER "编译IgH适配契约，不启用真实总线" OFF)
if(BENCH_BUILD_IGH_ADAPTER)
    find_path(IGH_INCLUDE_DIR ecrt.h
        HINTS
            /workspace/rk3562-rt/ethercat/include
            /usr/include
            /usr/local/include
        REQUIRED)
    add_library(bench_igh_compilecheck OBJECT src/IghPort.cpp)
    target_include_directories(bench_igh_compilecheck PRIVATE include ${IGH_INCLUDE_DIR})
    target_compile_definitions(bench_igh_compilecheck PRIVATE BENCH_IGH_PROVIDE_NATIVE)
    target_compile_features(bench_igh_compilecheck PRIVATE cxx_std_17)
    set_target_properties(bench_igh_compilecheck PROPERTIES AUTOMOC OFF AUTOUIC OFF AUTORCC OFF)
endif()

if(BUILD_TESTING)
    add_executable(test_igh_port tests/test_igh_port.cpp src/IghPort.cpp)
    target_include_directories(test_igh_port PRIVATE include)
    target_compile_features(test_igh_port PRIVATE cxx_std_17)
    # 注意：不要定义 BENCH_IGH_PROVIDE_NATIVE，这样测试无需链接真实 IgH 库。
    add_test(NAME igh_port_fake COMMAND test_igh_port)
endif()
