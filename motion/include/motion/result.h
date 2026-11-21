#ifndef MOTION_RESULT_H
#define MOTION_RESULT_H

#include <cstdint>

namespace motion {

enum class Status : std::uint8_t {
    Ok = 0,
    Rejected,
    InvalidArgument,
    Infeasible,
    Expired,
    QueueFull,
    Duplicate,
    LeaseConflict,
    CapabilityMissing,
    NotActive,
    Faulted,
    WouldBlockSend,  // 异步 SDO 余量不足，必须推迟，不得挤占统一发送
    SeqLockInvalid,  // 序号锁重试耗尽，本拍快照按年龄作废
    Timeout,
    Unsupported
};

struct Result {
    Status status = Status::Ok;
    const char *reason = nullptr;

    static Result ok() { return Result{Status::Ok, nullptr}; }
    static Result err(Status s, const char *why)
    {
        Result r;
        r.status = s;
        r.reason = why;
        return r;
    }

    bool isOk() const { return status == Status::Ok; }
};

}  // namespace motion

#endif  // MOTION_RESULT_H
