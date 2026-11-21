#ifndef HARDWAREACCESSPOLICY_H
#define HARDWAREACCESSPOLICY_H

// 本次交付只允许离线软件验证。配置、UI和模拟反馈都不能修改此策略。
// 真正IgH生产后端/周期反馈及联锁尚未实现；后续需另行审查硬件接入，不以旧Modbus兜底。
namespace HardwareAccessPolicy {
inline constexpr bool enabled = false;
}
#endif // HARDWAREACCESSPOLICY_H
