#pragma once

#include <cstddef>
#include <cstdint>

namespace bench {

// 固定容量：准备阶段写入，周期阶段不再分配。
inline constexpr std::size_t kIghMaxSlaves = 8;
inline constexpr std::size_t kIghMaxPdoEntries = 64;
inline constexpr std::size_t kIghMaxDomainBytes = 4096;

// 显式生命周期阶段。Stopped 表示已去激活，不表示驱动已安全停机。
enum class IghPhase : std::uint8_t {
    Idle = 0,
    Prepared,
    Bound,
    Active,
    Stopped,
};

enum class IghBackend : std::uint8_t {
    Unspecified = 0, // 未知后端，必须拒绝
    FakeInjected = 1,
    RealIgh = 2,
};

enum class IghStatus : std::uint32_t {
    Ok = 0,
    NotOwner,
    InvalidConfig,
    UnknownBackend,
    UnknownPolicy,
    RealAccessDenied, // 双真实策略未同时允许
    NativeApiUnavailable,
    IdentityMismatch,
    IncompleteApi,
    WrongPhase,
    AlreadyPrepared,
    NotPrepared,
    NotBound,
    NotActivated,
    BindOutOfRange,
    BindMismatch,
    ActivateFailed,
    DomainSizeUnknown,
    DomainTooSmall,
    ReceiveFailed,
    SendRejected,
    FeedbackInvalid,
    StopIssued, // 已停止周期收发/已去激活，不得理解为硬件安全停止成功
    RollbackComplete,
    InternalError,
};

// 唯一owner令牌。周期路径只比较该值，不引入系统调用。
struct IghOwner {
    std::uint64_t id = 0;
};

// 双真实策略：二者必须同时为true才允许走 RealIgh 并调用真实主站入口。默认全部关闭。
struct IghRealAccessPolicy {
    bool hardwareAccessEnabled = false;
    bool ighMasterAccessEnabled = false;
    std::uint32_t reservedFlags = 0; // 非0视为未知策略，拒绝猜测
};

struct IghSlaveIdentity {
    std::uint32_t vendor = 0;
    std::uint32_t product = 0;
    std::uint32_t revision = 0;
    std::uint16_t alias = 0;
    std::uint16_t position = 0;
    bool hasRevision = false; // 未显式给出修订号则拒绝，不默认放过
};

struct IghPrepareConfig {
    unsigned masterIndex = 0;
    IghBackend backend = IghBackend::Unspecified;
    IghRealAccessPolicy policy{};
    std::uint8_t slaveCount = 0;
    IghSlaveIdentity slaves[kIghMaxSlaves]{};
};

// 绑定必须给出期望偏移与bit位，随后与主站返回值核对，不得采用未知偏移。
struct IghPdoBinding {
    std::uint16_t slaveIndex = 0;
    std::uint16_t index = 0;
    std::uint8_t subindex = 0;
    std::uint8_t bitLength = 0;
    std::uint16_t expectedByteOffset = 0;
    std::uint8_t expectedBitPosition = 0;
    bool offsetProvided = false;
    bool bitPositionProvided = false;
};

struct IghBoundEntry {
    std::uint16_t slaveIndex = 0;
    std::uint16_t index = 0;
    std::uint8_t subindex = 0;
    std::uint8_t bitLength = 0;
    std::uint16_t byteOffset = 0;
    std::uint8_t bitPosition = 0;
};

struct IghMasterStateView {
    unsigned slavesResponding = 0;
    unsigned alStates = 0;
    bool linkUp = false;
};

struct IghDomainStateView {
    unsigned workingCounter = 0;
    unsigned wcState = 0; // 0=Zero, 1=Incomplete, 2=Complete，与IgH ec_wc_state_t一致
    unsigned redundancyActive = 0;
};

struct IghSlaveStateView {
    bool online = false;
    bool operational = false;
    unsigned alState = 0;
    bool valid = false;
};

// 输入快照。feedbackValid 仅在本周期成功接收并完成工作计数后为真；
// 不得把未接收的零缓冲或命令回显当作实测。
struct IghInputFrame {
    const std::uint8_t *data = nullptr;
    std::size_t size = 0;
    IghMasterStateView master{};
    IghDomainStateView domain{};
    bool masterStateValid = false;
    bool domainStateValid = false;
    bool receivedThisCycle = false;
    bool feedbackValid = false;
    IghStatus reason = IghStatus::NotActivated;
};

// 可注入的主站函数表。测试可注入fake；真实表仅在提供官方ecrt.h时编译。
struct IghApi {
    void *(*requestMaster)(unsigned masterIndex) = nullptr;
    void (*releaseMaster)(void *master) = nullptr;
    void *(*createDomain)(void *master) = nullptr;
    void *(*slaveConfig)(void *master, std::uint16_t alias, std::uint16_t position,
                         std::uint32_t vendor, std::uint32_t product) = nullptr;
    // 0=身份一致；非0=不匹配或无法读取。需要核对revision时必须提供，缺失则拒绝。
    int (*verifySlaveIdentity)(void *master, std::uint16_t alias, std::uint16_t position,
                               std::uint32_t vendor, std::uint32_t product,
                               std::uint32_t revision) = nullptr;
    int (*registerPdoEntry)(void *slaveConfig, std::uint16_t index, std::uint8_t subindex,
                            void *domain, unsigned *bitPosition) = nullptr;
    int (*activate)(void *master) = nullptr;
    int (*deactivate)(void *master) = nullptr;
    std::size_t (*domainSize)(const void *domain) = nullptr;
    std::uint8_t *(*domainData)(const void *domain) = nullptr;
    int (*masterReceive)(void *master) = nullptr;
    int (*domainProcess)(void *domain) = nullptr;
    int (*domainQueue)(void *domain) = nullptr;
    int (*masterSend)(void *master) = nullptr;
    int (*masterState)(const void *master, IghMasterStateView *out) = nullptr;
    int (*domainState)(const void *domain, IghDomainStateView *out) = nullptr;
    int (*slaveConfigState)(const void *slaveConfig, IghSlaveStateView *out) = nullptr;
};

#ifdef BENCH_IGH_PROVIDE_NATIVE
// 绑定官方 ecrt_*，仅用于对照编译；不得在未授权的双真实策略下调用。
IghApi ighNativeApi() noexcept;
#endif

class IghPort {
  public:
    IghPort() = default;
    IghPort(const IghPort &) = delete;
    IghPort &operator=(const IghPort &) = delete;
    IghPort(IghPort &&) = delete;
    IghPort &operator=(IghPort &&) = delete;
    // 析构只释放资源，不声称安全停止成功，也不写控制字。
    ~IghPort();

    static bool realAccessAllowed(const IghRealAccessPolicy &policy) noexcept;
    static const char *statusName(IghStatus status) noexcept;
    static std::size_t spanBytes(std::uint16_t byteOffset, std::uint8_t bitPosition,
                                 std::uint8_t bitLength) noexcept;

    // 非周期：准备 / 绑定PDO / 激活 / 停止 / 释放。失败回滚，不猜测未知配置。
    IghStatus prepare(IghOwner owner, const IghPrepareConfig &config, const IghApi &api) noexcept;
    IghStatus bindPdo(IghOwner owner, const IghPdoBinding *entries, std::size_t count) noexcept;
    IghStatus activate(IghOwner owner) noexcept;
    // 停止周期收发并去激活。成功也只返回 StopIssued，不自动使能/断使能，不声称硬件安全停止。
    IghStatus stop(IghOwner owner) noexcept;
    // 释放主站。激活态必须先 stop；空闲态幂等成功。
    IghStatus release(IghOwner owner) noexcept;

    // 周期：预分配，无文件I/O、动态分配或阻塞。
    IghStatus receive(IghOwner owner) noexcept;
    IghStatus inputState(IghOwner owner, IghInputFrame &out) noexcept;
    IghStatus queueSend(IghOwner owner) noexcept;

    // 与现有stub命名兼容的别名，语义与 receive / queueSend 相同。
    IghStatus cycleReceive(IghOwner owner) noexcept { return receive(owner); }
    IghStatus cycleSend(IghOwner owner) noexcept { return queueSend(owner); }

    IghPhase phase() const noexcept { return phase_; }
    IghStatus lastStatus() const noexcept { return lastStatus_; }
    bool isActivated() const noexcept { return phase_ == IghPhase::Active; }
    bool domainSizeKnown() const noexcept { return domainSizeKnown_; }
    std::size_t domainSize() const noexcept { return domainSizeKnown_ ? domainSize_ : 0; }
    std::size_t bindingCount() const noexcept { return bindingCount_; }
    const IghBoundEntry *bindings() const noexcept { return bindings_; }
    // 仅激活后可用；调用方据此编解码，本端口不自动写控制字。
    std::uint8_t *processImage(IghOwner owner) noexcept;
    const std::uint8_t *processImage(IghOwner owner) const noexcept;
    std::uint8_t slaveCount() const noexcept { return slaveCount_; }
    IghStatus slaveState(IghOwner owner, std::uint16_t slaveIndex, IghSlaveStateView &out) noexcept;

  private:
    bool isOwner(IghOwner owner) const noexcept;
    IghStatus fail(IghStatus status) noexcept;
    IghStatus ok(IghStatus status = IghStatus::Ok) noexcept;
    bool apiComplete(const IghApi &api, bool needIdentityVerify) const noexcept;
    IghStatus validateConfig(const IghPrepareConfig &config) const noexcept;
    IghStatus validateBinding(const IghPdoBinding &entry) const noexcept;
    void clearRuntime() noexcept;
    void rollbackToIdle() noexcept;
    IghStatus checkBindingsFit(std::size_t size) const noexcept;

    IghOwner owner_{};
    IghApi api_{};
    IghPhase phase_ = IghPhase::Idle;
    IghStatus lastStatus_ = IghStatus::Ok;
    IghBackend backend_ = IghBackend::Unspecified;
    void *master_ = nullptr;
    void *domain_ = nullptr;
    void *slaveHandles_[kIghMaxSlaves]{};
    IghSlaveIdentity slaves_[kIghMaxSlaves]{};
    std::uint8_t slaveCount_ = 0;
    IghBoundEntry bindings_[kIghMaxPdoEntries]{};
    std::size_t bindingCount_ = 0;
    std::uint8_t *domainData_ = nullptr;
    std::size_t domainSize_ = 0;
    bool domainSizeKnown_ = false;
    bool receivedThisCycle_ = false;
};

inline bool IghPort::realAccessAllowed(const IghRealAccessPolicy &policy) noexcept {
    return policy.hardwareAccessEnabled && policy.ighMasterAccessEnabled &&
           policy.reservedFlags == 0;
}

} // namespace bench
