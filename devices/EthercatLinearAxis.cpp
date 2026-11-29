#include "EthercatLinearAxis.h"
#include "ethercat/cia402.h"
#include "ethercat/cycle_core.h"
#include "ethercat/axis_units.h"
#include <QtGlobal>
#include <cmath>

EthercatLinearAxis::EthercatLinearAxis(const LinearAxisJson& cfg, EthercatCycle* cycle, QObject* parent)
    : IMotor(parent), m_cfg(cfg), m_as(linear_as_axis(cfg)), m_cycle(cycle)
{
    m_softFwd = axis_soft_limit_forward(m_as);
    m_softRev = axis_soft_limit_reverse(m_as);
    m_jogUser = cfg.jog_speed.value_or(10000);
    if (axis_unit_is_counts(m_as))
        m_window = 2;
    else {
        int32_t one = 0;
        if (axis_user_to_rel_counts(m_as, 0.01, one) && one != 0)
            m_window = std::max(2, (int)std::llround(std::abs((double)one)));
        else
            m_window = 2;
    }
    applyLoadedZero();
}

void EthercatLinearAxis::applyLoadedZero()
{
    if (m_cfg.zero_counts) {
        m_zero = *m_cfg.zero_counts;
        m_have_zero = true;
    }
}

bool EthercatLinearAxis::usesCounts() const
{
    return axis_unit_is_counts(m_as);
}

QString EthercatLinearAxis::unitSuffix() const
{
    return axis_unit_suffix(m_as);
}

int EthercatLinearAxis::displayDecimals() const
{
    return user_unit_decimals(axis_effective_op(m_as), axis_effective_factor(m_as), axis_unit_is_counts(m_as));
}

int32_t EthercatLinearAxis::toRelativeCounts(double user, bool* ok) const
{
    int32_t s = 0;
    bool good = axis_user_to_rel_counts(m_as, user, s);
    if (ok) *ok = good;
    return good ? s : 0;
}

double EthercatLinearAxis::fromCounts(int32_t counts) const
{
    int32_t zero = m_have_zero ? m_zero : 0;
    return axis_actual_to_user(m_as, counts, zero);
}

void EthercatLinearAxis::initialize() {}

bool EthercatLinearAxis::submit(uint8_t type, int32_t v0, int32_t v1)
{
    if (!m_cycle) return false;
    if (type == CMD_QUICKSTOP)
        return m_cycle->requestQuickStop(LINEAR_AXIS_BIT);
    MotionCmd cmd;
    cmd.type = type;
    cmd.axis_mask = LINEAR_AXIS_BIT;
    cmd.value[0] = v0;
    cmd.value[1] = v1;
    return m_cycle->submit(cmd);
}

void EthercatLinearAxis::requestEnable() { submit(CMD_ENABLE, 0); }
void EthercatLinearAxis::requestDisable() { submit(CMD_DISABLE, 0); }
void EthercatLinearAxis::requestQuickStop() { submit(CMD_QUICKSTOP, 0); }
void EthercatLinearAxis::clearQuickStop() { submit(CMD_CLEAR_QUICKSTOP, 0); }
void EthercatLinearAxis::stop()
{
    requestDisable();
    emit stopped();
}
void EthercatLinearAxis::emergencyStop()
{
    requestQuickStop();
    emit emergencyStopped();
}
void EthercatLinearAxis::clearEmergency() { clearQuickStop(); }

void EthercatLinearAxis::moveToPosition(double target, quint16, bool relative)
{
    if (relative) {
        emit errorOccurred(QStringLiteral("直线步进只支持相对软件零点的绝对位置，不做相对移动"));
        return;
    }
    int32_t s = 0;
    if (!axis_user_to_rel_counts(m_as, target, s)) {
        emit errorOccurred(QStringLiteral("目标超出计数范围"));
        return;
    }
    int32_t vel = 0;
    if (m_cfg.max_speed)
        axis_user_to_rel_counts(m_as, *m_cfg.max_speed, vel);
    if (vel < 0) vel = -vel;
    submit(CMD_LINEAR_PP, s, vel);
}

void EthercatLinearAxis::startJog(int direction)
{
    int dir = (direction < 0) ? -1 : 1;
    int32_t vel = 0;
    if (!axis_user_to_rel_counts(m_as, m_jogUser, vel) || vel == 0) {
        emit errorOccurred(QStringLiteral("JOG 速度无效"));
        return;
    }
    if (vel < 0) vel = -vel;
    submit(CMD_LINEAR_JOG, dir * vel);
}

void EthercatLinearAxis::stopJog()
{
    submit(CMD_LINEAR_JOG, 0);
}

void EthercatLinearAxis::setZero()
{
    submit(CMD_LINEAR_SET_ZERO, 0);
}

void EthercatLinearAxis::applySnap(const BusSnapshot& s)
{
    const auto& L = s.linear;
    const bool configured = L.configured;
    const bool valid = configured && s.exchange_ok && L.pdo_valid;
    if (L.have_zero) {
        m_zero = L.zero;
        m_have_zero = true;
    }
    emit rawEncoderChanged(L.actual, valid);
    if (valid)
        emit positionChanged(fromCounts(L.actual));

    if (L.move_seq != m_seen_move_seq || !m_seen_move_seq_valid) {
        m_seen_move_seq = L.move_seq;
        m_seen_move_seq_valid = true;
        m_reached_latched = false;
    }

    MotorStatus st{};
    st.axisConfigured = configured;
    st.axisPresent = L.present;
    st.feedbackValid = valid;
    st.qsLatched = configured && L.qs_latched;
    if (valid) {
        auto view = cia402_decode_statusword(L.statusword);
        st.statusword = L.statusword;
        st.errorCode = L.error_code;
        st.ciaState = (uint8_t)view.state;
        st.ciaName = QString::fromUtf8(cia402_state_name(view.state));
        st.enabled = view.operation_enabled;
        st.quickStopActive = view.quick_stop_active;
        st.fault = view.fault || view.fault_reaction;
        st.switchedOn = view.switched_on;
        st.running = L.running && view.operation_enabled;
        st.targetReached = L.at_target;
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
        st.ciaName = configured ? QStringLiteral("反馈无效") : QStringLiteral("未启用");
    }
    emit statusChanged(st);
}
