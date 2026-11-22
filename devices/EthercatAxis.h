#ifndef ETHERCATAXIS_H
#define ETHERCATAXIS_H

#include "IMotor.h"
#include "ethercat/EthercatCycle.h"

class EthercatAxis : public IMotor {
    Q_OBJECT
public:
    EthercatAxis(int index, const AxisJson& cfg, EthercatCycle* cycle, QObject* parent = nullptr);
    void initialize() override;
    void moveToPosition(double target_mm, quint16 speed, bool relative = false) override;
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
    void applySnap(const BusSnapshot& s);

private:
    bool submit(uint8_t type, int32_t value);
    int32_t toCounts(double mm) const;

    int m_index = 0;
    AxisJson m_cfg;
    EthercatCycle* m_cycle = nullptr;
    double m_soft = 60;
    int32_t m_zero = 0;
    bool m_have_zero = false;
};
#endif
