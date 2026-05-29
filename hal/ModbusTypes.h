#ifndef MODBUSTYPES_H
#define MODBUSTYPES_H

#include <QtGlobal>
#include <QVector>

// 电机状态字位定义（PA_004）
struct MotorStatus {
    bool targetReached : 1;  // Bit0 到位
    bool homingComplete : 1; // Bit1 回零完成
    bool running : 1;        // Bit2 电机运行
    bool fault : 1;          // Bit3 故障
    bool enabled : 1;        // Bit4 电机使能
    bool posLimit : 1;       // Bit5 正软限位
    bool negLimit : 1;       // Bit6 负软限位

    static MotorStatus fromUInt16(quint16 value) {
        MotorStatus s;
        s.targetReached  = (value & 0x01);
        s.homingComplete = (value & 0x02);
        s.running        = (value & 0x04);
        s.fault          = (value & 0x08);
        s.enabled        = (value & 0x10);
        s.posLimit       = (value & 0x20);
        s.negLimit       = (value & 0x40);
        return s;
    }
};

// 控制字位定义（PA_04E）
namespace ControlWord {
    constexpr quint16 POSITIONING  = 0x01;  // Bit0 定位控制
    constexpr quint16 ABSOLUTE     = 0x02;  // Bit1 定位模式: 1=绝对位置, 0=相对位置
    constexpr quint16 SWITCH_MODE  = 0x04;  // Bit2 打断当前运动
    constexpr quint16 JOG          = 0x08;  // Bit3 JOG控制(不使用)
    constexpr quint16 HOMING       = 0x10;  // Bit4 回零控制
    constexpr quint16 STOP         = 0x20;  // Bit5 停止控制
    constexpr quint16 EMERGENCY    = 0x40;  // Bit6 急停控制

    inline quint16 positioningStart() { return POSITIONING | ABSOLUTE; }  // Bit0+Bit1 = 绝对位置启动
    inline quint16 homingStart()     { return HOMING; }
    inline quint16 stopCmd()         { return STOP; }
    inline quint16 emergencyCmd()    { return EMERGENCY; }
}

// Modbus 命令优先级
enum class CommandPriority {
    Emergency = 0,  // P0: 急停
    User = 1,       // P1: 用户操作命令
    Poll = 2        // P2: 后台轮询
};

// Modbus 命令结构
struct ModbusCommand {
    CommandPriority priority = CommandPriority::Poll;
    quint8 slaveId = 0;
    quint16 startAddress = 0;
    QVector<quint16> writeValues;  // 写命令的数据
    quint16 readCount = 0;         // 读命令的寄存器数量
    bool isWrite = false;
};

// 轮询任务定义
struct PollTask {
    quint8 slaveId;
    quint16 startAddress;
    quint16 count;
};

#endif // MODBUSTYPES_H
