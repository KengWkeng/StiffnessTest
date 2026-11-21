# 运动核心独立构建：不修改仓库根 CMakeLists.txt（头文件冻结后才与对方共同改交界文件）。
# 不依赖 Qt 或 IgH。

CXX ?= g++
CXXFLAGS ?= -std=c++17 -Wall -Wextra -Werror -O2
INCLUDES = -Iinclude -Itests

SRC = \
	src/planner.cpp \
	src/ipc.cpp \
	src/virtual_clock.cpp \
	src/simulated_axis.cpp \
	src/constraints.cpp \
	src/safety.cpp \
	src/csp.cpp \
	src/motion_service.cpp \
	src/stiffness_adapt.cpp \
	src/simulated_runtime.cpp

BUILD = build

TESTS = \
	test_command_lifecycle \
	test_planners \
	test_csp_proxy \
	test_constraints \
	test_ipc_expiry \
	test_virtual_cycle \
	test_stiffness_facade

.PHONY: all test clean

all: test

$(BUILD):
	mkdir -p $(BUILD)

$(BUILD)/libmotion.a: $(SRC) | $(BUILD)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -c $(SRC)
	mkdir -p $(BUILD)
	mv *.o $(BUILD)/
	ar rcs $@ $(BUILD)/*.o

define TEST_RULE
$(BUILD)/$(1): tests/$(1).cpp $(BUILD)/libmotion.a tests/test_support.h
	$(CXX) $(CXXFLAGS) $(INCLUDES) tests/$(1).cpp $(BUILD)/libmotion.a -o $$@
endef

$(foreach t,$(TESTS),$(eval $(call TEST_RULE,$(t))))

test: $(foreach t,$(TESTS),$(BUILD)/$(t))
	@set -e; \
	for t in $(TESTS); do \
		echo "===== $$t ====="; \
		$(BUILD)/$$t; \
	done; \
	echo "===== all motion core tests passed ====="

clean:
	rm -rf $(BUILD) *.o
