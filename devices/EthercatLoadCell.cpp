#include "EthercatLoadCell.h"

EthercatLoadCell::EthercatLoadCell(EthercatCycle* cycle, QObject* parent)
    : ILoadCell(parent), m_cycle(cycle)
{
}

void EthercatLoadCell::setZero()
{
    m_pending = true;
}

void EthercatLoadCell::requestForce() {}

void EthercatLoadCell::applySnap(const BusSnapshot& s)
{
    if (!s.io_on) return;
    /* 溢出或非有限值保持上一显示，不把无效样本写成 0。 */
    if (!s.force_ok[0] || !s.force_ok[1]) return;
    if (m_pending && s.force_ok[0] && s.force_ok[1]) {
        m_zero[0] = s.force_y[0];
        m_zero[1] = s.force_y[1];
        m_pending = false;
    }
    double y0 = s.force_y[0] - m_zero[0];
    double y1 = s.force_y[1] - m_zero[1];
    emit forceRead(s.force_raw[0], s.force_raw[1], y0, y1);
    emit stages(s.force_raw[0], s.force_x[0], y0, s.force_raw[1], s.force_x[1], y1);
}
