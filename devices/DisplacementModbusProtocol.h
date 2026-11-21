#ifndef DISPLACEMENT_MODBUS_PROTOCOL_H
#define DISPLACEMENT_MODBUS_PROTOCOL_H

#include <cstdint>
#include <cstddef>

// 位移传感器 RS485 Modbus-RTU 协议常量与解码。
// 依据《位移传感器（485）使用说明书》独立核对（soffice 转出的文本），
// 不把第三方摘录当作已核实事实。
//
// 说明书已写明：默认 38400、8 数据位、无校验、1 停止位（8N1），半双工 RTU，
// 每帧间隔 30 ms；功能码 0x03 从 PDU 地址 0x0037 读 2 个寄存器，得到 4 字节
// 有符号大端整数；1 计数 = 100 nm = 0.1 um，十进制计数 / 10000 = 毫米。
// 写参数用 0x06：0x0030 从机地址、0x0031 波特率、0x0032 校验/停止位，
// 清零写 0x0036 = 0x0001。CRC 传输低字节在前。
//
// 说明书未写异常码和超时。下列假设须在测试与集成说明中保持可见：
// H1 异常响应：若从机返回 Modbus 异常功能码（功能码最高位置 1），视为失败，
//    不得把异常 PDU 当位移数据解码。本仓库现有 ModbusRtuAdapter 把
//    ProtocolError 计入超时统计，但未对在途请求发出 replyError。
// H2 超时：说明书无超时值。传感器实现不自编超时，依赖适配器；当前适配器
//    将单次超时硬编码为 200 ms、重试 1 次（配置里的 500 ms / 3 次未被采用）。
// H3 写功能码：清零与参数写必须是功能码 0x06、单寄存器。适配器对
//    长度为 1 的 sendWriteRequest 是否发出 0x06（而不是 0x10）取决于 Qt，
//    集成时需在目标 Qt 版本上核对；本模块只下发单寄存器写。
// H4 帧间隔：30 ms 是总线约束。当前轮询在一次 burst 内会在收到应答后立即
//    发下一帧，适配器未强制 30 ms 间隔。本次不改共享适配器，作为集成风险保留。
namespace displacement_modbus {

inline constexpr std::uint16_t kAddressRegister = 0x0030;
inline constexpr std::uint16_t kBaudRegister = 0x0031;
inline constexpr std::uint16_t kParityStopRegister = 0x0032;
inline constexpr std::uint16_t kZeroRegister = 0x0036;
inline constexpr std::uint16_t kZeroValue = 0x0001;
inline constexpr std::uint16_t kDisplacementRegister = 0x0037;
inline constexpr std::uint16_t kDisplacementRegisterCount = 2;
inline constexpr int kDefaultBaudRate = 38400;
inline constexpr int kInterFrameGapMs = 30;
inline constexpr double kCountsPerMillimetre = 10000.0;  // 1 计数 = 100 nm

struct DecodeResult {
    bool ok = false;
    std::int32_t rawCounts = 0;
    double value_mm = 0.0;
    const char *error = nullptr;
};

// 将 0x03 读回的两个保持寄存器解码为毫米。regs[0] 为高 16 位（大端）。
inline DecodeResult decodeDisplacementMm(const std::uint16_t *regs, std::size_t count)
{
    DecodeResult result;
    if (regs == nullptr || count < kDisplacementRegisterCount) {
        result.error = "need two holding registers starting at 0x0037";
        return result;
    }
    const std::uint32_t rawUnsigned =
        (static_cast<std::uint32_t>(regs[0]) << 16) | static_cast<std::uint32_t>(regs[1]);
    result.rawCounts = static_cast<std::int32_t>(rawUnsigned);
    result.value_mm = static_cast<double>(result.rawCounts) / kCountsPerMillimetre;
    result.ok = true;
    return result;
}

// 写应答一般回显地址与写入值；部分 Qt 版本可能给出空数据单元，此时只核对地址。
inline bool isZeroWriteEcho(std::uint16_t address, const std::uint16_t *values, std::size_t count)
{
    if (address != kZeroRegister)
        return false;
    if (values == nullptr || count == 0)
        return true;
    return values[0] == kZeroValue;
}

}  // namespace displacement_modbus

#endif  // DISPLACEMENT_MODBUS_PROTOCOL_H
