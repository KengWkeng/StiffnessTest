#include "bench/IghPort.h"

#ifdef BENCH_IGH_PROVIDE_NATIVE
#include <ecrt.h>
#endif

namespace bench {
namespace {

constexpr unsigned kWcComplete = 2; // 与 ec_wc_state_t::EC_WC_COMPLETE 一致

} // namespace

const char *IghPort::statusName(IghStatus status) noexcept {
    switch (status) {
    case IghStatus::Ok:
        return "Ok";
    case IghStatus::NotOwner:
        return "NotOwner";
    case IghStatus::InvalidConfig:
        return "InvalidConfig";
    case IghStatus::UnknownBackend:
        return "UnknownBackend";
    case IghStatus::UnknownPolicy:
        return "UnknownPolicy";
    case IghStatus::RealAccessDenied:
        return "RealAccessDenied";
    case IghStatus::NativeApiUnavailable:
        return "NativeApiUnavailable";
    case IghStatus::IdentityMismatch:
        return "IdentityMismatch";
    case IghStatus::IncompleteApi:
        return "IncompleteApi";
    case IghStatus::WrongPhase:
        return "WrongPhase";
    case IghStatus::AlreadyPrepared:
        return "AlreadyPrepared";
    case IghStatus::NotPrepared:
        return "NotPrepared";
    case IghStatus::NotBound:
        return "NotBound";
    case IghStatus::NotActivated:
        return "NotActivated";
    case IghStatus::BindOutOfRange:
        return "BindOutOfRange";
    case IghStatus::BindMismatch:
        return "BindMismatch";
    case IghStatus::ActivateFailed:
        return "ActivateFailed";
    case IghStatus::DomainSizeUnknown:
        return "DomainSizeUnknown";
    case IghStatus::DomainTooSmall:
        return "DomainTooSmall";
    case IghStatus::ReceiveFailed:
        return "ReceiveFailed";
    case IghStatus::SendRejected:
        return "SendRejected";
    case IghStatus::FeedbackInvalid:
        return "FeedbackInvalid";
    case IghStatus::StopIssued:
        return "StopIssued";
    case IghStatus::RollbackComplete:
        return "RollbackComplete";
    case IghStatus::InternalError:
        return "InternalError";
    }
    return "UnknownStatus";
}

std::size_t IghPort::spanBytes(std::uint16_t byteOffset, std::uint8_t bitPosition,
                               std::uint8_t bitLength) noexcept {
    const unsigned bits = unsigned(bitPosition) + unsigned(bitLength);
    return std::size_t(byteOffset) + (bits + 7u) / 8u;
}

bool IghPort::isOwner(IghOwner owner) const noexcept {
    return owner_.id != 0 && owner.id == owner_.id;
}

IghStatus IghPort::fail(IghStatus status) noexcept {
    lastStatus_ = status;
    return status;
}

IghStatus IghPort::ok(IghStatus status) noexcept {
    lastStatus_ = status;
    return status;
}

bool IghPort::apiComplete(const IghApi &api, bool needIdentityVerify) const noexcept {
    if (!api.requestMaster || !api.releaseMaster || !api.createDomain || !api.slaveConfig ||
        !api.registerPdoEntry || !api.activate || !api.deactivate || !api.domainSize ||
        !api.domainData || !api.masterReceive || !api.domainProcess || !api.domainQueue ||
        !api.masterSend || !api.masterState || !api.domainState)
        return false;
    if (needIdentityVerify && !api.verifySlaveIdentity)
        return false;
    return true;
}

IghStatus IghPort::validateConfig(const IghPrepareConfig &config) const noexcept {
    if (config.backend != IghBackend::FakeInjected && config.backend != IghBackend::RealIgh)
        return IghStatus::UnknownBackend;
    if (config.policy.reservedFlags != 0)
        return IghStatus::UnknownPolicy;
    if (config.backend == IghBackend::RealIgh && !realAccessAllowed(config.policy))
        return IghStatus::RealAccessDenied;
    if (config.slaveCount == 0 || config.slaveCount > kIghMaxSlaves)
        return IghStatus::InvalidConfig;
    for (std::uint8_t i = 0; i < config.slaveCount; ++i) {
        const auto &s = config.slaves[i];
        if (s.vendor == 0 || s.product == 0 || !s.hasRevision)
            return IghStatus::InvalidConfig;
    }
    return IghStatus::Ok;
}

IghStatus IghPort::validateBinding(const IghPdoBinding &entry) const noexcept {
    if (entry.slaveIndex >= slaveCount_)
        return IghStatus::BindOutOfRange;
    if (entry.index == 0 || entry.bitLength == 0 || entry.bitLength > 64)
        return IghStatus::InvalidConfig;
    if (!entry.offsetProvided || !entry.bitPositionProvided)
        return IghStatus::InvalidConfig;
    if (entry.expectedBitPosition > 7)
        return IghStatus::BindOutOfRange;
    const auto end = spanBytes(entry.expectedByteOffset, entry.expectedBitPosition, entry.bitLength);
    if (end == 0 || end > kIghMaxDomainBytes)
        return IghStatus::BindOutOfRange;
    return IghStatus::Ok;
}

void IghPort::clearRuntime() noexcept {
    for (std::size_t i = 0; i < kIghMaxSlaves; ++i)
        slaveHandles_[i] = nullptr;
    domain_ = nullptr;
    domainData_ = nullptr;
    domainSize_ = 0;
    domainSizeKnown_ = false;
    bindingCount_ = 0;
    receivedThisCycle_ = false;
}

void IghPort::rollbackToIdle() noexcept {
    if (phase_ == IghPhase::Active && api_.deactivate && master_)
        (void)api_.deactivate(master_);
    if (master_ && api_.releaseMaster)
        api_.releaseMaster(master_);
    master_ = nullptr;
    clearRuntime();
    slaveCount_ = 0;
    api_ = {};
    backend_ = IghBackend::Unspecified;
    owner_ = {};
    phase_ = IghPhase::Idle;
}

IghStatus IghPort::checkBindingsFit(std::size_t size) const noexcept {
    if (bindingCount_ == 0)
        return IghStatus::NotBound;
    for (std::size_t i = 0; i < bindingCount_; ++i) {
        const auto &b = bindings_[i];
        if (spanBytes(b.byteOffset, b.bitPosition, b.bitLength) > size)
            return IghStatus::DomainTooSmall;
    }
    return IghStatus::Ok;
}

IghPort::~IghPort() {
    // 仅释放主站资源；不写PDO、不声称安全停止。
    if (master_ && api_.releaseMaster) {
        if (phase_ == IghPhase::Active && api_.deactivate)
            (void)api_.deactivate(master_);
        api_.releaseMaster(master_);
    }
    master_ = nullptr;
    clearRuntime();
    phase_ = IghPhase::Idle;
}

IghStatus IghPort::prepare(IghOwner owner, const IghPrepareConfig &config,
                           const IghApi &api) noexcept {
    if (owner.id == 0)
        return fail(IghStatus::InvalidConfig);
    if (phase_ != IghPhase::Idle)
        return fail(phase_ == IghPhase::Prepared || phase_ == IghPhase::Bound ||
                            phase_ == IghPhase::Active
                        ? IghStatus::AlreadyPrepared
                        : IghStatus::WrongPhase);

    const auto cfgStatus = validateConfig(config);
    if (cfgStatus != IghStatus::Ok)
        return fail(cfgStatus);

    bool needVerify = false;
    for (std::uint8_t i = 0; i < config.slaveCount; ++i)
        if (config.slaves[i].hasRevision)
            needVerify = true;
    if (!apiComplete(api, needVerify))
        return fail(IghStatus::IncompleteApi);

    owner_ = owner;
    api_ = api;
    backend_ = config.backend;
    slaveCount_ = config.slaveCount;
    for (std::uint8_t i = 0; i < slaveCount_; ++i)
        slaves_[i] = config.slaves[i];

    master_ = api_.requestMaster(config.masterIndex);
    if (!master_) {
        rollbackToIdle();
        return fail(IghStatus::RollbackComplete);
    }
    domain_ = api_.createDomain(master_);
    if (!domain_) {
        rollbackToIdle();
        return fail(IghStatus::RollbackComplete);
    }
    for (std::uint8_t i = 0; i < slaveCount_; ++i) {
        const auto &s = slaves_[i];
        if (api_.verifySlaveIdentity) {
            if (api_.verifySlaveIdentity(master_, s.alias, s.position, s.vendor, s.product,
                                         s.revision) != 0) {
                rollbackToIdle();
                return fail(IghStatus::IdentityMismatch);
            }
        }
        slaveHandles_[i] = api_.slaveConfig(master_, s.alias, s.position, s.vendor, s.product);
        if (!slaveHandles_[i]) {
            rollbackToIdle();
            return fail(IghStatus::RollbackComplete);
        }
    }
    phase_ = IghPhase::Prepared;
    return ok();
}

IghStatus IghPort::bindPdo(IghOwner owner, const IghPdoBinding *entries, std::size_t count) noexcept {
    if (phase_ == IghPhase::Idle)
        return fail(IghStatus::NotPrepared);
    if (!isOwner(owner))
        return fail(IghStatus::NotOwner);
    if (phase_ != IghPhase::Prepared && phase_ != IghPhase::Bound)
        return fail(IghStatus::WrongPhase);
    if (!entries || count == 0 || count > kIghMaxPdoEntries)
        return fail(IghStatus::InvalidConfig);

    // 先完整校验，失败不保留半成品绑定。
    for (std::size_t i = 0; i < count; ++i) {
        const auto st = validateBinding(entries[i]);
        if (st != IghStatus::Ok) {
            bindingCount_ = 0;
            phase_ = IghPhase::Prepared;
            return fail(st);
        }
    }

    bindingCount_ = 0;
    for (std::size_t i = 0; i < count; ++i) {
        const auto &e = entries[i];
        unsigned bitPosition = 0;
        const int offset = api_.registerPdoEntry(slaveHandles_[e.slaveIndex], e.index, e.subindex,
                                                 domain_, &bitPosition);
        if (offset < 0 || bitPosition > 7) {
            bindingCount_ = 0;
            phase_ = IghPhase::Prepared;
            return fail(IghStatus::BindOutOfRange);
        }
        if (unsigned(offset) != e.expectedByteOffset ||
            unsigned(bitPosition) != e.expectedBitPosition) {
            bindingCount_ = 0;
            phase_ = IghPhase::Prepared;
            return fail(IghStatus::BindMismatch);
        }
        auto &b = bindings_[bindingCount_++];
        b.slaveIndex = e.slaveIndex;
        b.index = e.index;
        b.subindex = e.subindex;
        b.bitLength = e.bitLength;
        b.byteOffset = std::uint16_t(offset);
        b.bitPosition = std::uint8_t(bitPosition);
    }
    phase_ = IghPhase::Bound;
    return ok();
}

IghStatus IghPort::activate(IghOwner owner) noexcept {
    if (phase_ == IghPhase::Idle)
        return fail(IghStatus::NotPrepared);
    if (!isOwner(owner))
        return fail(IghStatus::NotOwner);
    if (phase_ != IghPhase::Bound)
        return fail(phase_ == IghPhase::Prepared ? IghStatus::NotBound : IghStatus::WrongPhase);
    if (bindingCount_ == 0)
        return fail(IghStatus::NotBound);

    if (api_.activate(master_) != 0) {
        rollbackToIdle();
        return fail(IghStatus::ActivateFailed);
    }

    // 映射后的域大小只能在激活后取得，必须复核所有绑定是否仍落在域内。
    const std::size_t size = api_.domainSize(domain_);
    std::uint8_t *data = api_.domainData(domain_);
    const auto fit = (size == 0 || size > kIghMaxDomainBytes || !data)
                         ? IghStatus::DomainSizeUnknown
                         : checkBindingsFit(size);
    if (fit != IghStatus::Ok) {
        if (api_.deactivate)
            (void)api_.deactivate(master_);
        rollbackToIdle();
        return fail(fit == IghStatus::Ok ? IghStatus::DomainSizeUnknown : fit);
    }
    domainSize_ = size;
    domainData_ = data;
    domainSizeKnown_ = true;
    receivedThisCycle_ = false;
    phase_ = IghPhase::Active;
    return ok();
}

IghStatus IghPort::stop(IghOwner owner) noexcept {
    if (phase_ == IghPhase::Idle)
        return fail(IghStatus::NotPrepared);
    if (!isOwner(owner))
        return fail(IghStatus::NotOwner);
    if (phase_ == IghPhase::Stopped)
        return ok(IghStatus::StopIssued); // 幂等，仍不得理解为安全停止成功

    if (phase_ == IghPhase::Active && api_.deactivate && master_) {
        (void)api_.deactivate(master_);
        // 去激活后 domain / slave_config 已失效。
        clearRuntime();
        // 保留slaveCount与身份，仅供诊断；句柄已清空。
        phase_ = IghPhase::Stopped;
        return ok(IghStatus::StopIssued);
    }
    // Prepared/Bound：放弃尚未激活的配置，不写过程数据。
    if (master_ && api_.releaseMaster)
        api_.releaseMaster(master_);
    master_ = nullptr;
    clearRuntime();
    slaveCount_ = 0;
    api_ = {};
    backend_ = IghBackend::Unspecified;
    owner_ = {};
    phase_ = IghPhase::Idle;
    return ok(IghStatus::StopIssued);
}

IghStatus IghPort::release(IghOwner owner) noexcept {
    if (phase_ == IghPhase::Idle) {
        // 空闲释放幂等，无需owner。
        return ok();
    }
    if (!isOwner(owner))
        return fail(IghStatus::NotOwner);
    if (phase_ == IghPhase::Active)
        return fail(IghStatus::WrongPhase); // 必须先显式stop，避免把释放说成安全停止
    if (master_ && api_.releaseMaster)
        api_.releaseMaster(master_);
    master_ = nullptr;
    clearRuntime();
    slaveCount_ = 0;
    api_ = {};
    backend_ = IghBackend::Unspecified;
    owner_ = {};
    phase_ = IghPhase::Idle;
    return ok();
}

IghStatus IghPort::receive(IghOwner owner) noexcept {
    receivedThisCycle_ = false;
    if (phase_ != IghPhase::Active || !master_ || !domain_)
        return fail(phase_ != IghPhase::Idle && !isOwner(owner) ? IghStatus::NotOwner
                                                               : IghStatus::NotActivated);
    if (!isOwner(owner))
        return fail(IghStatus::NotOwner);
    if (api_.masterReceive(master_) != 0 || api_.domainProcess(domain_) != 0)
        return fail(IghStatus::ReceiveFailed);
    receivedThisCycle_ = true;
    return ok();
}

IghStatus IghPort::inputState(IghOwner owner, IghInputFrame &out) noexcept {
    out = {};
    if (phase_ != IghPhase::Active || !domainData_ || !domainSizeKnown_) {
        if (phase_ != IghPhase::Idle && !isOwner(owner)) {
            out.reason = IghStatus::NotOwner;
            return fail(IghStatus::NotOwner);
        }
        out.reason = IghStatus::NotActivated;
        return fail(IghStatus::NotActivated);
    }
    if (!isOwner(owner)) {
        out.reason = IghStatus::NotOwner;
        return fail(IghStatus::NotOwner);
    }
    out.data = domainData_;
    out.size = domainSize_;
    out.receivedThisCycle = receivedThisCycle_;
    if (api_.masterState && api_.masterState(master_, &out.master) == 0)
        out.masterStateValid = true;
    if (api_.domainState && api_.domainState(domain_, &out.domain) == 0)
        out.domainStateValid = true;

    // 未完成本周期接收、工作计数不完整、或状态不可读时，反馈一律无效。
    // 不把激活后的零填充缓冲区或未接收数据当作实测值。
    const bool wcComplete = out.domainStateValid && out.domain.wcState == kWcComplete;
    if (!receivedThisCycle_ || !out.domainStateValid || !wcComplete) {
        out.feedbackValid = false;
        out.reason = IghStatus::FeedbackInvalid;
        return fail(IghStatus::FeedbackInvalid);
    }
    out.feedbackValid = true;
    out.reason = IghStatus::Ok;
    return ok();
}

IghStatus IghPort::queueSend(IghOwner owner) noexcept {
    if (phase_ != IghPhase::Active || !master_ || !domain_)
        return fail(phase_ != IghPhase::Idle && !isOwner(owner) ? IghStatus::NotOwner
                                                               : IghStatus::SendRejected); // 未激活零发送
    if (!isOwner(owner))
        return fail(IghStatus::NotOwner);
    if (api_.domainQueue(domain_) != 0 || api_.masterSend(master_) != 0)
        return fail(IghStatus::SendRejected);
    return ok();
}

std::uint8_t *IghPort::processImage(IghOwner owner) noexcept {
    if (!isOwner(owner) || phase_ != IghPhase::Active)
        return nullptr;
    return domainData_;
}

const std::uint8_t *IghPort::processImage(IghOwner owner) const noexcept {
    if (!isOwner(owner) || phase_ != IghPhase::Active)
        return nullptr;
    return domainData_;
}

IghStatus IghPort::slaveState(IghOwner owner, std::uint16_t slaveIndex,
                              IghSlaveStateView &out) noexcept {
    out = {};
    if (!isOwner(owner))
        return fail(IghStatus::NotOwner);
    if (phase_ != IghPhase::Active)
        return fail(IghStatus::NotActivated);
    if (slaveIndex >= slaveCount_ || !slaveHandles_[slaveIndex])
        return fail(IghStatus::BindOutOfRange);
    if (!api_.slaveConfigState)
        return fail(IghStatus::IncompleteApi);
    if (api_.slaveConfigState(slaveHandles_[slaveIndex], &out) != 0)
        return fail(IghStatus::FeedbackInvalid);
    out.valid = true;
    return ok();
}

#ifdef BENCH_IGH_PROVIDE_NATIVE
namespace {

void *nativeRequestMaster(unsigned masterIndex) { return ecrt_request_master(masterIndex); }

void nativeReleaseMaster(void *master) {
    if (master)
        ecrt_release_master(static_cast<ec_master_t *>(master));
}

void *nativeCreateDomain(void *master) {
    return master ? ecrt_master_create_domain(static_cast<ec_master_t *>(master)) : nullptr;
}

void *nativeSlaveConfig(void *master, std::uint16_t alias, std::uint16_t position,
                        std::uint32_t vendor, std::uint32_t product) {
    return master ? ecrt_master_slave_config(static_cast<ec_master_t *>(master), alias, position,
                                             vendor, product)
                  : nullptr;
}

int nativeVerifySlaveIdentity(void *master, std::uint16_t alias, std::uint16_t position,
                              std::uint32_t vendor, std::uint32_t product, std::uint32_t revision) {
    if (!master)
        return -1;
    ec_slave_info_t info{};
    if (ecrt_master_get_slave(static_cast<ec_master_t *>(master), position, &info) != 0)
        return -1;
    if (info.vendor_id != vendor || info.product_code != product ||
        info.revision_number != revision)
        return 1;
    if (alias != 0 && info.alias != alias)
        return 1;
    return 0;
}

int nativeRegisterPdoEntry(void *slaveConfig, std::uint16_t index, std::uint8_t subindex,
                           void *domain, unsigned *bitPosition) {
    if (!slaveConfig || !domain || !bitPosition)
        return -1;
    return ecrt_slave_config_reg_pdo_entry(static_cast<ec_slave_config_t *>(slaveConfig), index,
                                           subindex, static_cast<ec_domain_t *>(domain),
                                           bitPosition);
}

int nativeActivate(void *master) {
    return master ? ecrt_master_activate(static_cast<ec_master_t *>(master)) : -1;
}

int nativeDeactivate(void *master) {
    return master ? ecrt_master_deactivate(static_cast<ec_master_t *>(master)) : -1;
}

std::size_t nativeDomainSize(const void *domain) {
    return domain ? ecrt_domain_size(static_cast<const ec_domain_t *>(domain)) : 0;
}

std::uint8_t *nativeDomainData(const void *domain) {
    return domain ? ecrt_domain_data(static_cast<const ec_domain_t *>(domain)) : nullptr;
}

int nativeMasterReceive(void *master) {
    return master ? ecrt_master_receive(static_cast<ec_master_t *>(master)) : -1;
}

int nativeDomainProcess(void *domain) {
    return domain ? ecrt_domain_process(static_cast<ec_domain_t *>(domain)) : -1;
}

int nativeDomainQueue(void *domain) {
    return domain ? ecrt_domain_queue(static_cast<ec_domain_t *>(domain)) : -1;
}

int nativeMasterSend(void *master) {
    return master ? ecrt_master_send(static_cast<ec_master_t *>(master)) : -1;
}

int nativeMasterState(const void *master, IghMasterStateView *out) {
    if (!master || !out)
        return -1;
    ec_master_state_t state{};
    const int rc = ecrt_master_state(static_cast<const ec_master_t *>(master), &state);
    if (rc != 0)
        return rc;
    out->slavesResponding = state.slaves_responding;
    out->alStates = state.al_states;
    out->linkUp = state.link_up != 0;
    return 0;
}

int nativeDomainState(const void *domain, IghDomainStateView *out) {
    if (!domain || !out)
        return -1;
    ec_domain_state_t state{};
    const int rc = ecrt_domain_state(static_cast<const ec_domain_t *>(domain), &state);
    if (rc != 0)
        return rc;
    out->workingCounter = state.working_counter;
    out->wcState = unsigned(state.wc_state);
    out->redundancyActive = state.redundancy_active;
    return 0;
}

int nativeSlaveConfigState(const void *slaveConfig, IghSlaveStateView *out) {
    if (!slaveConfig || !out)
        return -1;
    ec_slave_config_state_t state{};
    const int rc = ecrt_slave_config_state(static_cast<const ec_slave_config_t *>(slaveConfig),
                                           &state);
    if (rc != 0)
        return rc;
    out->online = state.online != 0;
    out->operational = state.operational != 0;
    out->alState = state.al_state;
    out->valid = true;
    return 0;
}

} // namespace

IghApi ighNativeApi() noexcept {
    IghApi api{};
    api.requestMaster = nativeRequestMaster;
    api.releaseMaster = nativeReleaseMaster;
    api.createDomain = nativeCreateDomain;
    api.slaveConfig = nativeSlaveConfig;
    api.verifySlaveIdentity = nativeVerifySlaveIdentity;
    api.registerPdoEntry = nativeRegisterPdoEntry;
    api.activate = nativeActivate;
    api.deactivate = nativeDeactivate;
    api.domainSize = nativeDomainSize;
    api.domainData = nativeDomainData;
    api.masterReceive = nativeMasterReceive;
    api.domainProcess = nativeDomainProcess;
    api.domainQueue = nativeDomainQueue;
    api.masterSend = nativeMasterSend;
    api.masterState = nativeMasterState;
    api.domainState = nativeDomainState;
    api.slaveConfigState = nativeSlaveConfigState;
    return api;
}
#endif

} // namespace bench
