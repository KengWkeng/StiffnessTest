#ifndef STIFFNESS_CIA402_H
#define STIFFNESS_CIA402_H

#include <stdint.h>

/* CiA402 状态机。一次调用只产生一条控制字。快速停止不会先发使能。 */

enum Cia402State {
    CIA402_NOT_READY = 0,
    CIA402_SWITCH_ON_DISABLED,
    CIA402_READY,
    CIA402_SWITCHED_ON,
    CIA402_OPERATION_ENABLED,
    CIA402_QUICK_STOP,
    CIA402_FAULT_REACTION,
    CIA402_FAULT,
    CIA402_UNKNOWN
};

enum Cia402Goal {
    CIA402_GOAL_DISABLE = 0,
    CIA402_GOAL_READY,
    CIA402_GOAL_SWITCHED_ON,
    CIA402_GOAL_OPERATION,
    CIA402_GOAL_QUICK_STOP
};

struct Cia402Fsm {
    Cia402Goal goal;
    uint8_t fault_reset_phase;
    uint16_t fault_reset_left_ms;
};

void cia402_init(Cia402Fsm* fsm);
Cia402State cia402_state_from_statusword(uint16_t statusword);

/* 按 CiA402 状态字译码。快停必须是状态 (mask 0x006F)==0x0007（bit5 为低），不能单看某一位。 */
struct Cia402StatusView {
    Cia402State state;
    bool pattern_known;
    bool fault;
    bool fault_reaction;
    bool quick_stop_active;
    bool operation_enabled;
    bool switched_on;          /* Switched On 或 Operation Enabled */
    bool switch_on_disabled;
    bool voltage_enabled;      /* bit4 */
    bool warning;              /* bit7 */
    bool raw_target_reached_bit10; /* 原始 bit10，CSP 到位灯不单独用它 */
};

Cia402StatusView cia402_decode_statusword(uint16_t statusword);
int cia402_goal_reached(Cia402State state, Cia402Goal goal);
void cia402_request_fault_reset(Cia402Fsm* fsm);
uint16_t cia402_controlword(Cia402Fsm* fsm, Cia402State state, uint32_t elapsed_ms);

#endif
