#ifndef MOTORSTATUS_H
#define MOTORSTATUS_H

#include <QString>
#include <QMetaType>
#include <cstdint>

/* 界面灯只反映状态，不放位置/速度。使能等状态只来自 PDO 0x6041，不用 0x6061 或已提交命令代替。 */
struct MotorStatus {
    bool targetReached = false;      /* 软件到位窗口+连续周期，不是单纯 PP bit10 */
    bool quickStopActive = false;    /* 驱动 Quick Stop Active（6041 状态） */
    bool running = false;
    bool fault = false;
    bool enabled = false;            /* Operation Enabled */
    bool switchedOn = false;         /* 已接通：Switched On 或 Operation Enabled */
    bool qsLatched = false;          /* 软件快停锁存，与驱动快停不同 */
    bool feedbackValid = false;      /* PDO/WKC 有效；无效时灯区显示未知，不沿用旧绿色 */
    bool axisConfigured = false;     /* 配置启用 */
    bool axisPresent = false;
    uint16_t statusword = 0;
    uint16_t errorCode = 0;          /* 0x603F，供 tooltip/日志 */
    uint8_t ciaState = 0;
    QString ciaName;
};


Q_DECLARE_METATYPE(MotorStatus)
#endif
