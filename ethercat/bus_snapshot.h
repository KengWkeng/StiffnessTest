#ifndef STIFFNESS_BUS_SNAPSHOT_H
#define STIFFNESS_BUS_SNAPSHOT_H

#include <cstdint>

struct BusSnapshot {
    int32_t actual[2] = {0, 0};
    int32_t target[2] = {0, 0};
    int32_t zero[2] = {0, 0};
    bool have_zero[2] = {false, false};
    uint32_t move_seq[2] = {0, 0};
    uint32_t zero_seq[2] = {0, 0};
    int32_t master_s = 0;
    uint16_t statusword[2] = {0, 0};
    uint16_t controlword[2] = {0, 0};
    uint8_t cia_state[2] = {0, 0};
    bool axis_on[2] = {false, false};
    bool axis_enabled[2] = {false, false}; /* 配置启用 */
    bool operation_enabled[2] = {false, false};
    bool qs_latched[2] = {false, false};
    bool qs_active[2] = {false, false};
    bool at_target[2] = {false, false};
    bool running[2] = {false, false};
    bool fault[2] = {false, false};
    bool pdo_valid[2] = {false, false};
    uint16_t error_code[2] = {0, 0};
    double force_raw[2] = {0, 0};
    double force_x[2] = {0, 0};
    double force_y[2] = {0, 0};
    bool force_ok[2] = {false, false};
    bool io_on = false;
    bool sim = true;
    bool motion_allowed = false;
    bool exchange_ok = true;
    bool all_slaves_op = false; /* 登记的从站（伺服+IO+已启用直线轴）均已进 OP */
    bool mode_ok[2] = {false, false};
    uint16_t working_counter = 0;
    uint8_t al_state[4] = {0, 0, 0, 0}; /* axis0, axis1, io, linear */
    uint16_t al_status_code[4] = {0, 0, 0, 0}; /* 0/1 伺服，2 IO，3 直线步进 */
    uint32_t cycle = 0;
    uint32_t epoch = 0;

    /* 解耦直线步进。双轴运动不得改这些指令字段。 */
    struct {
        bool configured = false;
        bool present = false;
        bool pdo_valid = false;
        bool operation_enabled = false;
        bool switched_on = false;
        bool qs_latched = false;
        bool qs_active = false;
        bool fault = false;
        bool running = false;
        bool at_target = false;
        bool mode_ok = false;
        bool allow_motion = false;
        bool have_zero = false;
        int8_t mode = 0;
        int32_t actual = 0;
        int32_t target = 0;
        int32_t zero = 0;
        int32_t jog_vel = 0;
        uint16_t statusword = 0;
        uint16_t controlword = 0;
        uint16_t error_code = 0;
        uint8_t cia_state = 0;
        uint32_t move_seq = 0;
        uint32_t zero_seq = 0;
    } linear;
    char note[120] = {};
};

#endif
