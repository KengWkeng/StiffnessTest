# 运动核心独立构建；根工程也已纳入同一核心，不另建实现。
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

HEADERS = $(wildcard include/motion/*.h)
BUILD = build

TESTS = \
	test_admission_capacity \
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

$(BUILD)/libmotion.a: $(SRC) $(HEADERS) | $(BUILD)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -c $(SRC)
	mkdir -p $(BUILD)
	mv *.o $(BUILD)/
	ar rcs $@ $(BUILD)/*.o

define TEST_RULE
$(BUILD)/$(1): tests/$(1).cpp $(BUILD)/libmotion.a tests/test_support.h $(HEADERS)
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
