#ifndef STIFFNESS_BUS_SNAPSHOT_H
#define STIFFNESS_BUS_SNAPSHOT_H

#include <cstdint>

struct BusSnapshot {
    int32_t actual[2] = {0, 0};
    bool axis_on[2] = {false, false};
    bool axis_enabled[2] = {false, false};
    double force_raw[2] = {0, 0};
    double force_x[2] = {0, 0};
    double force_y[2] = {0, 0};
    bool force_ok[2] = {false, false};
    bool io_on = false;
    bool sim = true;
    bool motion_allowed = false;
    bool exchange_ok = true;
    bool mode_ok[2] = {false, false};
    char note[120] = {};
};

#endif
