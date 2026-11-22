#pragma once
#include "motion/axis.h"
#include <array>
#include <cstdint>
#include <cstring>

namespace bench {
struct DeviceIdentity {
    std::uint32_t vendor = 0, product = 0, revision = 0;
    std::uint16_t alias = 0, position = 0;
};
struct RawSample {
    std::int32_t raw = 0;
    std::uint64_t cycle = 0, receiveNs = 0;
    bool valid = false;
};
class IDevice {
  public:
    virtual ~IDevice() = default;
    virtual bool healthy() const noexcept = 0;
};
class IEthercatDevice : public IDevice {
  public:
    virtual DeviceIdentity identity() const noexcept = 0;
    // 映射配置与PDO边界校验在非周期阶段；不暴露master句柄。
    virtual bool decodeInputs(const std::uint8_t *, std::size_t, std::uint64_t,
                              std::uint64_t) noexcept = 0;
    virtual bool encodeOutputs(std::uint8_t *, std::size_t) const noexcept = 0;
};
class Cia402ServoDevice final : public IEthercatDevice {
  public:
    explicit Cia402ServoDevice(DeviceIdentity id) : id_(id) {}
    DeviceIdentity identity() const noexcept override {
        return id_;
    }
    bool healthy() const noexcept override {
        return valid_;
    }
    // 首版独立编解码测试帧，不冒充厂家现场PDO偏移。
    bool decodeInputs(const std::uint8_t *p, std::size_t n, std::uint64_t,
                      std::uint64_t) noexcept override {
        valid_ = false;
        if (!p || n < 6)
            return false;
        status_ = std::uint16_t(p[0]) | (std::uint16_t(p[1]) << 8);
        std::uint32_t x = 0;
        for (unsigned i = 0; i < 4; ++i)
            x |= std::uint32_t(p[i + 2]) << (8 * i);
        std::memcpy(&position_, &x, 4);
        valid_ = true;
        return true;
    }
    bool encodeOutputs(std::uint8_t *p, std::size_t n) const noexcept override {
        if (!p || n < 6)
            return false;
        p[0] = std::uint8_t(control_);
        p[1] = std::uint8_t(control_ >> 8);
        const auto x = std::uint32_t(target_);
        for (unsigned i = 0; i < 4; ++i)
            p[i + 2] = std::uint8_t(x >> (8 * i));
        return true;
    }
    std::int32_t position() const noexcept {
        return position_;
    }
    std::uint16_t status() const noexcept {
        return status_;
    }
    // 只有统一执行器写影子。此处无自动使能、故障复位或总线调用。
    void stage(std::uint16_t control, std::int32_t target) noexcept {
        control_ = control;
        target_ = target;
    }

  private:
    DeviceIdentity id_;
    bool valid_ = false;
    std::uint16_t status_ = 0, control_ = 0;
    std::int32_t position_ = 0, target_ = 0;
};
class AnalogInputDevice final : public IEthercatDevice {
  public:
    explicit AnalogInputDevice(DeviceIdentity id) : id_(id) {}
    DeviceIdentity identity() const noexcept override {
        return id_;
    }
    bool healthy() const noexcept override {
        return samples_[0].valid && samples_[1].valid;
    }
    bool decodeInputs(const std::uint8_t *p, std::size_t n, std::uint64_t cycle,
                      std::uint64_t now) noexcept override {
        for (auto &x : samples_)
            x.valid = false;
        if (!p || n < 8)
            return false;
        for (unsigned c = 0; c < 2; ++c) {
            std::uint32_t raw = 0;
            for (unsigned i = 0; i < 4; ++i)
                raw |= std::uint32_t(p[c * 4 + i]) << (i * 8);
            std::int32_t value;
            std::memcpy(&value, &raw, 4);
            samples_[c] = {value, cycle, now, true};
        }
        return true;
    }
    bool encodeOutputs(std::uint8_t *, std::size_t) const noexcept override {
        return true;
    }
    const std::array<RawSample, 2> &samples() const noexcept {
        return samples_;
    }

  private:
    DeviceIdentity id_;
    std::array<RawSample, 2> samples_{};
};
} // namespace bench
