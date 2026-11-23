#include "EthercatAxis.h"
#include "ethercat/cia402.h"

#include "ethercat/cycle_core.h"
#include <QtGlobal>
#include <cmath>

EthercatAxis::EthercatAxis(int index, const AxisJson& cfg, EthercatCycle* cycle, QObject* parent)
    : IMotor(parent), m_index(index), m_cfg(cfg), m_cycle(cycle)
{
    if (cfg.counts_per_unit && *cfg.counts_per_unit > 0) {
        m_soft = 60;
        m_window = std::max(2, (int)std::llround(0.01 * (*cfg.counts_per_unit)));
    } else {
        m_soft = 100000; /* counts 模式下的软件输入范围，不是机械行程 */
        m_window = 2;
    }
}

bool EthercatAxis::usesCounts() const
{
    if (m_cfg.counts_per_unit && *m_cfg.counts_per_unit != 0) return false;
    QString u = m_cfg.unit.trimmed().toLower();
    return u.isEmpty() || u == "counts" || u == "count" || u == "encoder";
}

double EthercatAxis::fromCounts(int32_t counts) const
{
    int32_t rel = counts - (m_have_zero ? m_zero : 0);
    if (m_cfg.counts_per_unit && *m_cfg.counts_per_unit != 0)
        return rel / (*m_cfg.counts_per_unit) * m_cfg.direction;
    return (double)rel;
}

int32_t EthercatAxis::toCounts(double user) const
{
    if (usesCounts()) {
        double counts = user + (m_have_zero ? m_zero : 0);
        if (counts > 2147483647.0) return 2147483647;
        if (counts < -2147483648.0) return (int32_t)(-2147483647 - 1);
        return (int32_t)std::llround(counts);
    }
    if (!m_cfg.counts_per_unit || *m_cfg.counts_per_unit == 0) return 0;
    double counts = user * (*m_cfg.counts_per_unit) * m_cfg.direction;
    if (m_have_zero) counts += m_zero;
    if (counts > 2147483647.0) return 2147483647;
    if (counts < -2147483648.0) return (int32_t)(-2147483647 - 1);
    return (int32_t)std::llround(counts);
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
    int32_t counts = 0;
    if (usesCounts()) {
        if (target > 2147483647.0 || target < -2147483648.0) {
            emit errorOccurred("目标超出 int32 计数范围");
            return;
        }
        if (relative)
            counts = (int32_t)std::llround(target);
        else
            counts = toCounts(target);
    } else if (!m_cfg.counts_per_unit) {
        emit errorOccurred("未配置 countsPerUnit，只能按编码器计数运动，不能按毫米解释输入");
        return;
    } else {
        if (relative)
            counts = (int32_t)std::llround(target * (*m_cfg.counts_per_unit) * m_cfg.direction);
        else
            counts = toCounts(target);
    }
    /* 不再暗含使能：未使能时命令会被周期层拒绝。 */
    submit(relative ? CMD_DELTA : CMD_ABSOLUTE, counts);
}

void EthercatAxis::setZero()
{
    BusSnapshot s;
    if (m_cycle && m_cycle->latest(s)) {
        m_zero = s.actual[m_index];
        m_have_zero = true;
    }
    emit zeroSetComplete();
}

void EthercatAxis::requestStatus() {}
void EthercatAxis::requestPosition() {}
void EthercatAxis::requestSpeed() {}

void EthercatAxis::applySnap(const BusSnapshot& s)
{
    if (m_index < 0 || m_index > 1) return;
    const bool configured = s.axis_enabled[m_index];
    const bool valid = configured && s.exchange_ok && s.pdo_valid[m_index];
    if (valid) {
        emit positionChanged(fromCounts(s.actual[m_index]));
    }
    MotorStatus st{};
    st.axisConfigured = configured;
    st.axisPresent = s.axis_on[m_index];
    st.feedbackValid = valid;
    st.qsLatched = configured && s.qs_latched[m_index]; /* 软件锁存，与驱动快停分开 */
    if (valid) {
        auto view = cia402_decode_statusword(s.statusword[m_index]);
        st.statusword = s.statusword[m_index];
        st.errorCode = s.error_code[m_index];
        st.ciaState = (uint8_t)view.state;
        st.ciaName = QString::fromUtf8(cia402_state_name(view.state));
        /* 使能/故障/已接通/驱动快停只按 6041，不用 mode_ok 或已提交命令。 */
        st.enabled = view.operation_enabled;
        st.quickStopActive = view.quick_stop_active;
        st.fault = view.fault || view.fault_reaction;
        st.switchedOn = view.switched_on;
        st.running = s.running[m_index] && view.operation_enabled;
        /* 到位用周期窗口逻辑，不单独把 PP bit10 当成 CSP 到位。 */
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
