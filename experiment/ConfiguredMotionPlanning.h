#ifndef CONFIGUREDMOTIONPLANNING_H
#define CONFIGUREDMOTIONPLANNING_H

#include "HardwareInventory.h"
#include "motion/planner.h"

// 非实时薄适配：算法、单位和限值只有配置一个来源；起终点由业务调用方提供。
// 此类不持有运行时，不构造设备命令，不授予运动许可。
class ConfiguredMotionPlanning
{
public:
    static motion::PlanResult prepare(const HardwareInventory &inventory, const QString &axisId,
                                      double start, double end);
    // 业务现有接口使用毫米；这里只转换业务坐标，绝不采用旧串口脉冲常数。
    static motion::PlanResult prepareMillimetres(const HardwareInventory &inventory, const QString &axisId,
                                                 double startMm, double targetMm);
};
#endif // CONFIGUREDMOTIONPLANNING_H
