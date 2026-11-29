#ifndef MODBUSTYPES_H
#define MODBUSTYPES_H

#include <QtGlobal>
#include <QVector>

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
