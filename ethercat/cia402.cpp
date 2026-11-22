#include "cia402.h"

void cia402_init(Cia402Fsm* fsm)
{
    fsm->goal = CIA402_GOAL_DISABLE;
    fsm->fault_reset_phase = 0;
    fsm->fault_reset_left_ms = 0;
}

Cia402State cia402_state_from_statusword(uint16_t statusword)
{
    const uint16_t sw = (uint16_t)(statusword & 0x006Fu);
    const uint16_t no_qs = (uint16_t)(sw & (uint16_t)~0x0020u);
    if (no_qs == 0x0000u) return CIA402_NOT_READY;
    if (no_qs == 0x0040u) return CIA402_SWITCH_ON_DISABLED;
    if (sw == 0x0021u) return CIA402_READY;
    if (sw == 0x0023u) return CIA402_SWITCHED_ON;
    if (sw == 0x0027u) return CIA402_OPERATION_ENABLED;
    if (sw == 0x0007u) return CIA402_QUICK_STOP;
    if (no_qs == 0x000Fu) return CIA402_FAULT_REACTION;
    if (no_qs == 0x0008u) return CIA402_FAULT;
    return CIA402_UNKNOWN;
}

int cia402_goal_reached(Cia402State state, Cia402Goal goal)
{
    switch (goal) {
    case CIA402_GOAL_DISABLE:
        return state == CIA402_SWITCH_ON_DISABLED || state == CIA402_NOT_READY;
    case CIA402_GOAL_READY:
        return state == CIA402_READY;
    case CIA402_GOAL_SWITCHED_ON:
        return state == CIA402_SWITCHED_ON;
    case CIA402_GOAL_OPERATION:
        return state == CIA402_OPERATION_ENABLED;
    case CIA402_GOAL_QUICK_STOP:
        return state == CIA402_QUICK_STOP || state == CIA402_SWITCH_ON_DISABLED;
    default:
        return 0;
    }
}

void cia402_request_fault_reset(Cia402Fsm* fsm)
{
    fsm->fault_reset_phase = 1;
    fsm->fault_reset_left_ms = 10;
}

uint16_t cia402_controlword(Cia402Fsm* fsm, Cia402State state, uint32_t elapsed_ms)
{
    if (fsm->fault_reset_phase != 0) {
        uint16_t reset_word = (fsm->fault_reset_phase == 1) ? 0x0080u : 0x0000u;
        if (elapsed_ms == 0) return reset_word;
        if ((uint32_t)fsm->fault_reset_left_ms <= elapsed_ms) {
            if (fsm->fault_reset_phase == 1) {
                fsm->fault_reset_phase = 2;
                fsm->fault_reset_left_ms = 10;
            } else {
                fsm->fault_reset_phase = 0;
                fsm->fault_reset_left_ms = 0;
            }
        } else {
            fsm->fault_reset_left_ms = (uint16_t)(fsm->fault_reset_left_ms - elapsed_ms);
        }
        return reset_word;
    }

    switch (state) {
    case CIA402_NOT_READY:
    case CIA402_FAULT_REACTION:
    case CIA402_FAULT:
    case CIA402_UNKNOWN:
        return 0x0000u;
    case CIA402_SWITCH_ON_DISABLED:
        if (fsm->goal == CIA402_GOAL_READY || fsm->goal == CIA402_GOAL_SWITCHED_ON
            || fsm->goal == CIA402_GOAL_OPERATION) {
            return 0x0006u;
        }
        return 0x0000u;
    case CIA402_READY:
        if (fsm->goal == CIA402_GOAL_DISABLE || fsm->goal == CIA402_GOAL_QUICK_STOP) return 0x0000u;
        if (fsm->goal == CIA402_GOAL_READY) return 0x0006u;
        return 0x0007u;
    case CIA402_SWITCHED_ON:
        if (fsm->goal == CIA402_GOAL_DISABLE || fsm->goal == CIA402_GOAL_QUICK_STOP) return 0x0000u;
        if (fsm->goal == CIA402_GOAL_READY) return 0x0006u;
        if (fsm->goal == CIA402_GOAL_SWITCHED_ON) return 0x0007u;
        return 0x000Fu;
    case CIA402_OPERATION_ENABLED:
        if (fsm->goal == CIA402_GOAL_QUICK_STOP) return 0x0002u;
        if (fsm->goal == CIA402_GOAL_DISABLE) return 0x0000u;
        if (fsm->goal == CIA402_GOAL_READY) return 0x0006u;
        if (fsm->goal == CIA402_GOAL_SWITCHED_ON) return 0x0007u;
        return 0x000Fu;
    case CIA402_QUICK_STOP:
        if (fsm->goal == CIA402_GOAL_OPERATION) return 0x000Fu;
        if (fsm->goal == CIA402_GOAL_QUICK_STOP) return 0x0002u;
        return 0x0000u;
    default:
        return 0x0000u;
    }
}
