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
    bool mode_ok[2] = {false, false};
    uint16_t working_counter = 0;
    uint8_t al_state[3] = {0, 0, 0}; /* axis0, axis1, io */
    uint16_t al_status_code[3] = {0, 0, 0};
    uint32_t cycle = 0;
    uint32_t epoch = 0;
    char note[120] = {};
};

#endif
