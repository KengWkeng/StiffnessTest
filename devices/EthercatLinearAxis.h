#ifndef ETHERCATLINEARAXIS_H
#define ETHERCATLINEARAXIS_H

#include "IMotor.h"
#include "ethercat/EthercatCycle.h"
#include "ethercat/app_config.h"
#include <algorithm>
#include <cmath>

/* 解耦直线步进。不进入 MotorCoordinator，不跟随虚拟主轴。 */
class EthercatLinearAxis : public IMotor {
    Q_OBJECT
public:
    EthercatLinearAxis(const LinearAxisJson& cfg, EthercatCycle* cycle, QObject* parent = nullptr);
    void initialize() override;
    void moveToPosition(double target, quint16 speed, bool relative = false) override;
    void requestEnable() override;
    void requestDisable() override;
    void requestQuickStop() override;
    void clearQuickStop() override;
    void stop() override;
    void emergencyStop() override;
    void clearEmergency() override;
    void setZero() override;
    void requestStatus() override {}
    void requestPosition() override {}
    void requestSpeed() override {}
    void startJog(int direction); /* +1 正，-1 反；按住连续 PV */
    void stopJog();               /* 松开：Halt 或速度清零，保持使能 */

    double softLimitForwardMm() const override { return m_softFwd; }
    double softLimitReverseMm() const override { return m_softRev; }
    double debugInputLimitMm() const override { return std::max(std::abs(m_softFwd), std::abs(m_softRev)); }
    int32_t targetWindowCounts() const override { return m_window; }
    bool usesCounts() const;
    int32_t toRelativeCounts(double user, bool* ok = nullptr) const;
    QString unitSuffix() const;
    int displayDecimals() const;
    double jogSpeedUser() const { return m_jogUser; }
    void applyLoadedZero();
    void applySnap(const BusSnapshot& s);
    int32_t rawZeroCounts() const { return m_zero; }
    bool hasZero() const { return m_have_zero; }
    const LinearAxisJson& config() const { return m_cfg; }

private:
    bool submit(uint8_t type, int32_t v0, int32_t v1 = 0);
    double fromCounts(int32_t counts) const;

    LinearAxisJson m_cfg;
    AxisJson m_as;
    EthercatCycle* m_cycle = nullptr;
    double m_softFwd = 100000;
    double m_softRev = -100000;
    double m_jogUser = 10000;
    int32_t m_zero = 0;
    bool m_have_zero = false;
    int32_t m_window = 2;
    bool m_reached_latched = false;
    uint16_t m_last_sw = 0;
    uint32_t m_seen_move_seq = 0;
    bool m_seen_move_seq_valid = false;
};
#endif
