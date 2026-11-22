#include "EthercatAxis.h"

#include <QtGlobal>
#include <cmath>

EthercatAxis::EthercatAxis(int index, const AxisJson& cfg, EthercatCycle* cycle, QObject* parent)
    : IMotor(parent), m_index(index), m_cfg(cfg), m_cycle(cycle)
{
    if (cfg.counts_per_unit && *cfg.counts_per_unit > 0) m_soft = 60;
}

void EthercatAxis::initialize() {}

int32_t EthercatAxis::toCounts(double mm) const
{
    if (!m_cfg.counts_per_unit || *m_cfg.counts_per_unit == 0) return 0;
    double counts = mm * (*m_cfg.counts_per_unit) * m_cfg.direction;
    if (m_have_zero) counts += m_zero;
    if (counts > 2147483647.0) return 2147483647;
    if (counts < -2147483648.0) return (int32_t)(-2147483647 - 1);
    return (int32_t)std::llround(counts);
}

bool EthercatAxis::submit(uint8_t type, int32_t value)
{
    if (!m_cycle) return false;
    MotionCmd cmd;
    cmd.epoch = m_cycle->epoch();
    cmd.seq = (uint32_t)m_index + 1;
    cmd.deadline_ns = 0;
    cmd.type = type;
    cmd.axis_mask = (uint8_t)(1u << m_index);
    cmd.value[m_index] = value;
    return m_cycle->submit(cmd);
}

void EthercatAxis::moveToPosition(double target_mm, quint16, bool relative)
{
    if (!m_cfg.counts_per_unit) {
        emit errorOccurred("未配置 countsPerUnit，只能做计数调试，不能按毫米运动");
        return;
    }
    /* 连接和复位不调用这里。显式移动才请求运行使能，重复使能不会重对齐。 */
    submit(CMD_ENABLE, 0);
    submit(relative ? CMD_DELTA : CMD_ABSOLUTE, toCounts(target_mm));
}

void EthercatAxis::stop()
{
    submit(CMD_DISABLE, 0);
    emit stopped();
}

void EthercatAxis::emergencyStop()
{
    /* 普通取消使能，不是安全停止。 */
    submit(CMD_DISABLE, 0);
    emit emergencyStopped();
}

void EthercatAxis::clearEmergency() {}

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
    int32_t counts = s.actual[m_index] - (m_have_zero ? m_zero : 0);
    double shown = counts;
    if (m_cfg.counts_per_unit && *m_cfg.counts_per_unit != 0)
        shown = counts / (*m_cfg.counts_per_unit) * m_cfg.direction;
    emit positionChanged(shown);
    MotorStatus st{};
    st.enabled = s.axis_on[m_index] && s.mode_ok[m_index];
    emit statusChanged(st);
}
