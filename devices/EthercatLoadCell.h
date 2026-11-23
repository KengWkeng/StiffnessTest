#ifndef ETHERCATLOADCELL_H
#define ETHERCATLOADCELL_H

#include "ILoadCell.h"
#include "ethercat/EthercatCycle.h"

class EthercatLoadCell : public ILoadCell {
    Q_OBJECT
public:
    explicit EthercatLoadCell(EthercatCycle* cycle, QObject* parent = nullptr);
    void setZero() override;
    void requestForce() override;
    double rawAlarmLimit() const override { return 0; }
    void applySnap(const BusSnapshot& s);
signals:
    void stages(double r0, double x0, double y0, double r1, double x1, double y1);
private:
    EthercatCycle* m_cycle = nullptr;
    double m_zero[2] = {0, 0};
    bool m_pending = false;
};
#endif
