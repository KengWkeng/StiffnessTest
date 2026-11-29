#include "EthercatAxis.h"
#include "ethercat/cia402.h"
#include "ethercat/app_config.h"
#include "ethercat/cycle_core.h"
#include <QtGlobal>
#include <cmath>
#include <algorithm>

EthercatAxis::EthercatAxis(int index, const AxisJson& cfg, EthercatCycle* cycle, QObject* parent)
    : IMotor(parent), m_index(index), m_cfg(cfg), m_cycle(cycle)
{
    m_softFwd = axis_soft_limit_forward(cfg);
    m_softRev = axis_soft_limit_reverse(cfg);
    if (axis_unit_is_counts(cfg))
        m_window = 2;
    else {
        int32_t one = 0;
        if (axis_user_to_rel_counts(cfg, 0.01, one) && one != 0)
            m_window = std::max(2, (int)std::llround(std::abs((double)one)));
        else
            m_window = 2;
    }
    applyLoadedZero();
}

void EthercatAxis::applyLoadedZero()
{
    if (m_cfg.zero_counts) {
        m_zero = *m_cfg.zero_counts;
        m_have_zero = true;
    }
}

bool EthercatAxis::usesCounts() const
{
    return axis_unit_is_counts(m_cfg);
}

int32_t EthercatAxis::toRelativeCounts(double user, bool* ok) const
{
    int32_t s = 0;
    bool good = axis_user_to_rel_counts(m_cfg, user, s);
    if (ok) *ok = good;
    return good ? s : 0;
}

double EthercatAxis::fromCounts(int32_t counts) const
{
    int32_t zero = m_have_zero ? m_zero : 0;
    return axis_actual_to_user(m_cfg, counts, zero);
}

int32_t EthercatAxis::toCounts(double user) const
{
    int32_t s = 0;
    if (!axis_user_to_rel_counts(m_cfg, user, s)) {
        if (user >= 0) return 2147483647;
        return (int32_t)(-2147483647 - 1);
    }
    bool ok = true;
    int32_t t = map_s_to_target(m_have_zero ? m_zero : 0, m_cfg.direction, s, ok);
    if (!ok) return s >= 0 ? 2147483647 : (int32_t)(-2147483647 - 1);
    return t;
}

void EthercatAxis::initialize() {}

bool EthercatAxis::submit(uint8_t type, int32_t value)
{
    if (!m_cycle) return false;
    if (type == CMD_QUICKSTOP)
        return m_cycle->requestQuickStop((uint8_t)(1u << m_index));
    MotionCmd cmd;
    cmd.type = type;
    cmd.axis_mask = (uint8_t)(1u << m_index);
    cmd.value[m_index] = value;
    if (m_index == 0) cmd.value[1] = 0;
    return m_cycle->submit(cmd);
}

void EthercatAxis::requestEnable() { submit(CMD_ENABLE, 0); }
void EthercatAxis::requestDisable() { submit(CMD_DISABLE, 0); }
void EthercatAxis::requestQuickStop() { submit(CMD_QUICKSTOP, 0); }
void EthercatAxis::clearQuickStop() { submit(CMD_CLEAR_QUICKSTOP, 0); }
void EthercatAxis::stop()
{
    requestDisable();
    emit stopped();
}
void EthercatAxis::emergencyStop()
{
    requestQuickStop();
    emit emergencyStopped();
}
void EthercatAxis::clearEmergency() { clearQuickStop(); }

void EthercatAxis::moveToPosition(double target, quint16, bool relative)
{
    int32_t s = 0;
    if (relative) {
        if (!axis_user_to_rel_counts(m_cfg, target, s)) {
            emit errorOccurred("相对目标超出计数范围");
            return;
        }
    } else {
        if (!axis_user_to_rel_counts(m_cfg, target, s)) {
            emit errorOccurred("目标超出计数范围");
            return;
        }
    }
    /* 不再暗含使能：未使能时命令会被周期层拒绝。相对/绝对都按相对 s 解释。 */
    submit(relative ? CMD_DELTA : CMD_ABSOLUTE, s);
}

void EthercatAxis::setZero()
{
    if (!m_cycle) return;
    MotionCmd cmd;
    cmd.type = CMD_SET_ZERO;
    cmd.axis_mask = (uint8_t)(1u << m_index);
    m_cycle->submit(cmd);
}

void EthercatAxis::requestStatus() {}
void EthercatAxis::requestPosition() {}
void EthercatAxis::requestSpeed() {}

void EthercatAxis::applySnap(const BusSnapshot& s)
{
    if (m_index < 0 || m_index > 1) return;
    const bool configured = s.axis_enabled[m_index];
    const bool valid = configured && s.exchange_ok && s.pdo_valid[m_index];
    if (s.have_zero[m_index]) {
        m_zero = s.zero[m_index];
        m_have_zero = true;
    }
    emit rawEncoderChanged(s.actual[m_index], valid);
    if (valid)
        emit positionChanged(fromCounts(s.actual[m_index]));

    if (s.move_seq[m_index] != m_seen_move_seq || !m_seen_move_seq_valid) {
        m_seen_move_seq = s.move_seq[m_index];
        m_seen_move_seq_valid = true;
        m_reached_latched = false;
    }

    MotorStatus st{};
    st.axisConfigured = configured;
    st.axisPresent = s.axis_on[m_index];
    st.feedbackValid = valid;
    st.qsLatched = configured && s.qs_latched[m_index];
    if (valid) {
        auto view = cia402_decode_statusword(s.statusword[m_index]);
        st.statusword = s.statusword[m_index];
        st.errorCode = s.error_code[m_index];
        st.ciaState = (uint8_t)view.state;
        st.ciaName = QString::fromUtf8(cia402_state_name(view.state));
        st.enabled = view.operation_enabled;
        st.quickStopActive = view.quick_stop_active;
        st.fault = view.fault || view.fault_reaction;
        st.switchedOn = view.switched_on;
        st.running = s.running[m_index] && view.operation_enabled;
        st.targetReached = s.at_target[m_index];
        if (st.fault && st.statusword != m_last_sw)
            emit faultOccurred(st.statusword);
        m_last_sw = st.statusword;
        if (st.targetReached && !m_reached_latched) {
            m_reached_latched = true;
            emit targetReached();
        }
        if (!st.targetReached) m_reached_latched = false;
    } else {
        m_reached_latched = false;
        st.ciaName = configured ? QString("反馈无效") : QString("未启用");
    }
    emit statusChanged(st);
}
