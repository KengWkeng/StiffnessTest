#ifndef MODBUSMOTOR_H
#define MODBUSMOTOR_H

#include "IMotor.h"
#include "experiment/ConfigManager.h"

class ModbusRtuAdapter;

// 电机寄存器地址（驱动器固件定义，不可修改）
namespace MotorRegs {
    constexpr quint16 PA_004_STATUS      = 0x0004;
    constexpr quint16 PA_005_ALARM       = 0x0005;
    constexpr quint16 PA_008_CURPOS_H    = 0x0008;
    constexpr quint16 PA_00A_CURSPEED    = 0x000A;
    constexpr quint16 PA_022_DIRECTION   = 0x0022;
    constexpr quint16 PA_024_LIMIT_STOP  = 0x0024;
    constexpr quint16 PA_025_SOFT_ENABLE = 0x0025;
    constexpr quint16 PA_036_SPEED       = 0x0036;
    constexpr quint16 PA_037_TARGET_H    = 0x0037;
    constexpr quint16 PA_040_HOMING      = 0x0040;
    constexpr quint16 PA_046_FWD_LIMIT_H = 0x0046;
    constexpr quint16 PA_048_REV_LIMIT_H = 0x0048;
    constexpr quint16 PA_04E_CONTROL     = 0x004E;
}

// setZero() 内部状态机步骤
enum class ZeroStep {
    Idle, WriteHomingMode, TriggerHoming,
    WaitComplete, WriteSoftLimitFwd, WriteSoftLimitRev,
    EnableSoftLimits, Done
};

class ModbusMotor : public IMotor {
    Q_OBJECT
public:
    ModbusMotor(const MotorConfig &config, ModbusRtuAdapter *adapter, QObject *parent = nullptr);

    // IMotor 接口实现
    void initialize() override;
    void moveToPosition(double target_mm, quint16 speed, bool relative = false) override;
    void stop() override;
    void emergencyStop() override;
    void clearEmergency() override;
    void setZero() override;
    void requestStatus() override;
    void requestPosition() override;
    void requestSpeed() override;

    double softLimitForwardMm() const override { return m_config.softLimitForward_mm; }
    double softLimitReverseMm() const override { return m_config.softLimitReverse_mm; }
    double debugInputLimitMm() const override { return m_config.debugInputLimit_mm; }

private slots:
    void onAdapterReply(quint8 slaveId, quint16 addr, QVector<quint16> values, qint64 timestampMs);

private:
    void sendUserWrite(quint16 addr, quint16 value);
    void sendUserWrite(quint16 addr, QVector<quint16> values);
    void advanceZeroSequence();
    bool isTargetReached(quint16 statusWord) const {
        return (statusWord & 0x01) && !(statusWord & 0x04);  // Bit0=1到位 且 Bit2=0停止
    }

    MotorConfig m_config;
    ModbusRtuAdapter *m_adapter;
    ZeroStep m_zeroStep = ZeroStep::Idle;
    bool m_lastTargetReached = false;  // 边沿检测：仅在未到位→到位时触发 targetReached
};

#endif // MODBUSMOTOR_H
