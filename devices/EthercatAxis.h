#ifndef ETHERCATAXIS_H
#define ETHERCATAXIS_H

#include "IMotor.h"
#include "ethercat/EthercatCycle.h"

class EthercatAxis : public IMotor {
    Q_OBJECT
public:
    EthercatAxis(int index, const AxisJson& cfg, EthercatCycle* cycle, QObject* parent = nullptr);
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
    void requestStatus() override;
    void requestPosition() override;
    void requestSpeed() override;
    double softLimitForwardMm() const override { return m_soft; }
    double softLimitReverseMm() const override { return -m_soft; }
    double debugInputLimitMm() const override { return m_soft; }
    int32_t targetWindowCounts() const override { return m_window; }
    bool usesCounts() const;
    void applySnap(const BusSnapshot& s);
    int index() const { return m_index; }

private:
    bool submit(uint8_t type, int32_t value);
    int32_t toCounts(double user) const;
    double fromCounts(int32_t counts) const;

    int m_index = 0;
    AxisJson m_cfg;
    EthercatCycle* m_cycle = nullptr;
    double m_soft = 60;
    int32_t m_zero = 0;
    bool m_have_zero = false;
    int32_t m_window = 2;
    bool m_reached_latched = false;
    uint16_t m_last_sw = 0;
};
#endif
