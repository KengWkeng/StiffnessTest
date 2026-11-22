#include "bench/IghPort.h"

#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <iostream>

namespace {
int checks = 0;

void check(bool x, int line) {
    ++checks;
    if (!x) {
        std::cerr << "failed line " << line << '\n';
        std::exit(1);
    }
}
} // namespace

#define CHECK(x) check((x), __LINE__)
#define CHECK_EQ(a, b) check((a) == (b), __LINE__)
#define CHECK_ST(st, expect) check((st) == (expect), __LINE__)

using namespace bench;

struct FakeMaster {
    unsigned index = 0;
    bool requested = false;
    bool released = false;
    bool domainCreated = false;
    bool active = false;
    int sendCount = 0;
    int receiveCount = 0;
    int queueCount = 0;
    int processCount = 0;
    int requestCount = 0;
    int releaseCount = 0;
    int activateCount = 0;
    int deactivateCount = 0;
    int registerCount = 0;
    bool failRequest = false;
    bool failDomain = false;
    bool failSlaveConfig = false;
    bool failRegister = false;
    bool failActivate = false;
    bool failReceive = false;
    bool failSend = false;
    bool identityMatch = true;
    int forcedOffset = -1;
    int forcedBit = -1;
    std::size_t domainBytes = 32;
    unsigned wcState = 2;
    unsigned workingCounter = 3;
    bool linkUp = true;
    unsigned alStates = 8;
    unsigned slavesResponding = 1;
    bool slaveOnline = true;
    bool slaveOperational = true;
    std::uint8_t image[kIghMaxDomainBytes]{};
    std::uint16_t lastAlias = 0;
    std::uint16_t lastPosition = 0;
    std::uint32_t lastVendor = 0;
    std::uint32_t lastProduct = 0;
    std::uint32_t lastRevision = 0;
};

FakeMaster *asMaster(void *p) { return static_cast<FakeMaster *>(p); }
const FakeMaster *asMaster(const void *p) { return static_cast<const FakeMaster *>(p); }

void *fakeRequestMaster(unsigned index) {
    // 通过线程局部/静态测试夹具设置当前对象。
    extern FakeMaster *g_bus;
    auto *bus = g_bus;
    if (!bus)
        return nullptr;
    ++bus->requestCount;
    if (bus->failRequest)
        return nullptr;
    bus->index = index;
    bus->requested = true;
    bus->released = false;
    return bus;
}

void fakeReleaseMaster(void *master) {
    auto *bus = asMaster(master);
    if (!bus)
        return;
    ++bus->releaseCount;
    bus->released = true;
    bus->requested = false;
    bus->active = false;
    bus->domainCreated = false;
}

void *fakeCreateDomain(void *master) {
    auto *bus = asMaster(master);
    if (!bus || bus->failDomain)
        return nullptr;
    bus->domainCreated = true;
    return bus;
}

void *fakeSlaveConfig(void *master, std::uint16_t alias, std::uint16_t position,
                      std::uint32_t vendor, std::uint32_t product) {
    auto *bus = asMaster(master);
    if (!bus || bus->failSlaveConfig)
        return nullptr;
    bus->lastAlias = alias;
    bus->lastPosition = position;
    bus->lastVendor = vendor;
    bus->lastProduct = product;
    return bus;
}

int fakeVerify(void *master, std::uint16_t alias, std::uint16_t position, std::uint32_t vendor,
               std::uint32_t product, std::uint32_t revision) {
    auto *bus = asMaster(master);
    if (!bus)
        return -1;
    bus->lastAlias = alias;
    bus->lastPosition = position;
    bus->lastVendor = vendor;
    bus->lastProduct = product;
    bus->lastRevision = revision;
    return bus->identityMatch ? 0 : 1;
}

int fakeRegister(void *slaveConfig, std::uint16_t, std::uint8_t, void *, unsigned *bitPosition) {
    auto *bus = asMaster(slaveConfig);
    if (!bus)
        return -1;
    ++bus->registerCount;
    if (bus->failRegister)
        return -1;
    if (bitPosition)
        *bitPosition = bus->forcedBit >= 0 ? unsigned(bus->forcedBit) : 0;
    if (bus->forcedOffset >= 0)
        return bus->forcedOffset;
    return 0;
}

int fakeActivate(void *master) {
    auto *bus = asMaster(master);
    if (!bus)
        return -1;
    ++bus->activateCount;
    if (bus->failActivate)
        return -1;
    bus->active = true;
    std::memset(bus->image, 0, sizeof(bus->image));
    return 0;
}

int fakeDeactivate(void *master) {
    auto *bus = asMaster(master);
    if (!bus)
        return -1;
    ++bus->deactivateCount;
    bus->active = false;
    return 0;
}

std::size_t fakeDomainSize(const void *domain) {
    auto *bus = asMaster(domain);
    return bus ? bus->domainBytes : 0;
}

std::uint8_t *fakeDomainData(const void *domain) {
    auto *bus = asMaster(const_cast<void *>(domain));
    return bus ? bus->image : nullptr;
}

int fakeReceive(void *master) {
    auto *bus = asMaster(master);
    if (!bus)
        return -1;
    ++bus->receiveCount;
    return bus->failReceive ? -1 : 0;
}

int fakeProcess(void *domain) {
    auto *bus = asMaster(domain);
    if (!bus)
        return -1;
    ++bus->processCount;
    return 0;
}

int fakeQueue(void *domain) {
    auto *bus = asMaster(domain);
    if (!bus)
        return -1;
    ++bus->queueCount;
    return 0;
}

int fakeSend(void *master) {
    auto *bus = asMaster(master);
    if (!bus)
        return -1;
    ++bus->sendCount;
    return bus->failSend ? -1 : 0;
}

int fakeMasterState(const void *master, IghMasterStateView *out) {
    auto *bus = asMaster(master);
    if (!bus || !out)
        return -1;
    out->slavesResponding = bus->slavesResponding;
    out->alStates = bus->alStates;
    out->linkUp = bus->linkUp;
    return 0;
}

int fakeDomainState(const void *domain, IghDomainStateView *out) {
    auto *bus = asMaster(domain);
    if (!bus || !out)
        return -1;
    out->workingCounter = bus->workingCounter;
    out->wcState = bus->wcState;
    out->redundancyActive = 0;
    return 0;
}

int fakeSlaveState(const void *slaveConfig, IghSlaveStateView *out) {
    auto *bus = asMaster(const_cast<void *>(slaveConfig));
    if (!bus || !out)
        return -1;
    out->online = bus->slaveOnline;
    out->operational = bus->slaveOperational;
    out->alState = bus->alStates;
    out->valid = true;
    return 0;
}

FakeMaster *g_bus = nullptr;

IghApi makeApi() {
    IghApi api{};
    api.requestMaster = fakeRequestMaster;
    api.releaseMaster = fakeReleaseMaster;
    api.createDomain = fakeCreateDomain;
    api.slaveConfig = fakeSlaveConfig;
    api.verifySlaveIdentity = fakeVerify;
    api.registerPdoEntry = fakeRegister;
    api.activate = fakeActivate;
    api.deactivate = fakeDeactivate;
    api.domainSize = fakeDomainSize;
    api.domainData = fakeDomainData;
    api.masterReceive = fakeReceive;
    api.domainProcess = fakeProcess;
    api.domainQueue = fakeQueue;
    api.masterSend = fakeSend;
    api.masterState = fakeMasterState;
    api.domainState = fakeDomainState;
    api.slaveConfigState = fakeSlaveState;
    return api;
}

IghPrepareConfig validConfig() {
    IghPrepareConfig cfg{};
    cfg.masterIndex = 0;
    cfg.backend = IghBackend::FakeInjected;
    cfg.slaveCount = 1;
    cfg.slaves[0].vendor = 0x00000001;
    cfg.slaves[0].product = 0x00000002;
    cfg.slaves[0].revision = 0x00000003;
    cfg.slaves[0].hasRevision = true;
    cfg.slaves[0].alias = 0;
    cfg.slaves[0].position = 0;
    return cfg;
}

IghPdoBinding validBinding(std::uint16_t offset = 0, std::uint8_t bits = 16) {
    IghPdoBinding b{};
    b.slaveIndex = 0;
    b.index = 0x6041;
    b.subindex = 0;
    b.bitLength = bits;
    b.expectedByteOffset = offset;
    b.expectedBitPosition = 0;
    b.offsetProvided = true;
    b.bitPositionProvided = true;
    return b;
}

const IghOwner kOwner{1};
const IghOwner kOther{2};

struct Session {
    FakeMaster bus{};
    IghPort port{};
    IghApi api = makeApi();
    Session() { g_bus = &bus; }
    ~Session() { g_bus = nullptr; }
};

bool bringToBound(Session &s, const IghPdoBinding *entries, std::size_t n) {
    return s.port.prepare(kOwner, validConfig(), s.api) == IghStatus::Ok &&
           s.port.bindPdo(kOwner, entries, n) == IghStatus::Ok;
}

bool bringToActive(Session &s) {
    auto b = validBinding();
    return bringToBound(s, &b, 1) && s.port.activate(kOwner) == IghStatus::Ok;
}

int main() {
    // 1. 配置非法
    {
        Session s;
        auto cfg = validConfig();
        cfg.backend = IghBackend::Unspecified;
        CHECK_ST(s.port.prepare(kOwner, cfg, s.api), IghStatus::UnknownBackend);
        CHECK_EQ(s.port.phase(), IghPhase::Idle);
        CHECK_EQ(s.bus.requestCount, 0);
    }
    {
        Session s;
        auto cfg = validConfig();
        cfg.slaves[0].vendor = 0;
        CHECK_ST(s.port.prepare(kOwner, cfg, s.api), IghStatus::InvalidConfig);
        CHECK_EQ(s.bus.requestCount, 0);
    }
    {
        Session s;
        auto cfg = validConfig();
        cfg.slaves[0].hasRevision = false;
        CHECK_ST(s.port.prepare(kOwner, cfg, s.api), IghStatus::InvalidConfig);
    }
    {
        Session s;
        auto cfg = validConfig();
        cfg.slaveCount = 0;
        CHECK_ST(s.port.prepare(kOwner, cfg, s.api), IghStatus::InvalidConfig);
    }
    {
        Session s;
        CHECK_ST(s.port.prepare(IghOwner{0}, validConfig(), s.api), IghStatus::InvalidConfig);
    }
    {
        Session s;
        auto cfg = validConfig();
        cfg.policy.reservedFlags = 1;
        CHECK_ST(s.port.prepare(kOwner, cfg, s.api), IghStatus::UnknownPolicy);
        CHECK_EQ(s.bus.requestCount, 0);
    }

    // 2. 身份不匹配
    {
        Session s;
        s.bus.identityMatch = false;
        CHECK_ST(s.port.prepare(kOwner, validConfig(), s.api), IghStatus::IdentityMismatch);
        CHECK_EQ(s.port.phase(), IghPhase::Idle);
        CHECK(s.bus.released);
        CHECK_EQ(s.bus.releaseCount, 1);
    }

    // 3. 双真实策略默认关闭：RealIgh 必须拒绝且零调用
    {
        Session s;
        auto cfg = validConfig();
        cfg.backend = IghBackend::RealIgh;
        CHECK(!IghPort::realAccessAllowed(cfg.policy));
        CHECK_ST(s.port.prepare(kOwner, cfg, s.api), IghStatus::RealAccessDenied);
        CHECK_EQ(s.bus.requestCount, 0);
        CHECK_EQ(s.port.phase(), IghPhase::Idle);
        cfg.policy.hardwareAccessEnabled = true;
        CHECK_ST(s.port.prepare(kOwner, cfg, s.api), IghStatus::RealAccessDenied);
        CHECK_EQ(s.bus.requestCount, 0);
        cfg.policy.ighMasterAccessEnabled = true;
        cfg.policy.reservedFlags = 4;
        CHECK_ST(s.port.prepare(kOwner, cfg, s.api), IghStatus::UnknownPolicy);
        CHECK_EQ(s.bus.requestCount, 0);
    }

    // 4. 错误顺序
    {
        Session s;
        auto b = validBinding();
        CHECK_ST(s.port.bindPdo(kOwner, &b, 1), IghStatus::NotPrepared);
        CHECK_ST(s.port.activate(kOwner), IghStatus::NotPrepared);
        CHECK_ST(s.port.receive(kOwner), IghStatus::NotActivated);
        CHECK_ST(s.port.prepare(kOwner, validConfig(), s.api), IghStatus::Ok);
        CHECK_ST(s.port.activate(kOwner), IghStatus::NotBound);
        CHECK_ST(s.port.receive(kOwner), IghStatus::NotActivated);
        CHECK_ST(s.port.queueSend(kOwner), IghStatus::SendRejected);
        CHECK_EQ(s.bus.sendCount, 0);
        CHECK_ST(s.port.prepare(kOwner, validConfig(), s.api), IghStatus::AlreadyPrepared);
    }

    // 5. 绑定越界 / 未知偏移 / bit位
    {
        Session s;
        CHECK_ST(s.port.prepare(kOwner, validConfig(), s.api), IghStatus::Ok);
        auto missing = validBinding();
        missing.offsetProvided = false;
        CHECK_ST(s.port.bindPdo(kOwner, &missing, 1), IghStatus::InvalidConfig);
        CHECK_EQ(s.port.phase(), IghPhase::Prepared);
        CHECK_EQ(s.port.bindingCount(), 0);
        auto badBit = validBinding();
        badBit.expectedBitPosition = 8;
        CHECK_ST(s.port.bindPdo(kOwner, &badBit, 1), IghStatus::BindOutOfRange);
        auto badSlave = validBinding();
        badSlave.slaveIndex = 3;
        CHECK_ST(s.port.bindPdo(kOwner, &badSlave, 1), IghStatus::BindOutOfRange);
        auto zeroIndex = validBinding();
        zeroIndex.index = 0;
        CHECK_ST(s.port.bindPdo(kOwner, &zeroIndex, 1), IghStatus::InvalidConfig);
    }

    // 6. 注册返回偏移与配置不符
    {
        Session s;
        s.bus.forcedOffset = 4;
        CHECK_ST(s.port.prepare(kOwner, validConfig(), s.api), IghStatus::Ok);
        auto b = validBinding(0);
        CHECK_ST(s.port.bindPdo(kOwner, &b, 1), IghStatus::BindMismatch);
        CHECK_EQ(s.port.phase(), IghPhase::Prepared);
        CHECK_EQ(s.port.bindingCount(), 0);
    }

    // 7. 注册失败回滚，不保留半成品
    {
        Session s;
        s.bus.failRegister = true;
        CHECK_ST(s.port.prepare(kOwner, validConfig(), s.api), IghStatus::Ok);
        IghPdoBinding entries[2]{validBinding(0), validBinding(2)};
        CHECK_ST(s.port.bindPdo(kOwner, entries, 2), IghStatus::BindOutOfRange);
        CHECK_EQ(s.port.bindingCount(), 0);
        CHECK_EQ(s.port.phase(), IghPhase::Prepared);
    }

    // 8. 各阶段失败回滚
    {
        Session s;
        s.bus.failRequest = true;
        CHECK_ST(s.port.prepare(kOwner, validConfig(), s.api), IghStatus::RollbackComplete);
        CHECK_EQ(s.port.phase(), IghPhase::Idle);
        CHECK(!s.bus.requested);
    }
    {
        Session s;
        s.bus.failDomain = true;
        CHECK_ST(s.port.prepare(kOwner, validConfig(), s.api), IghStatus::RollbackComplete);
        CHECK_EQ(s.port.phase(), IghPhase::Idle);
        CHECK(s.bus.released);
        CHECK_EQ(s.bus.releaseCount, 1);
    }
    {
        Session s;
        s.bus.failSlaveConfig = true;
        CHECK_ST(s.port.prepare(kOwner, validConfig(), s.api), IghStatus::RollbackComplete);
        CHECK_EQ(s.port.phase(), IghPhase::Idle);
        CHECK(s.bus.released);
    }
    {
        Session s;
        auto b = validBinding();
        CHECK(bringToBound(s, &b, 1));
        s.bus.failActivate = true;
        CHECK_ST(s.port.activate(kOwner), IghStatus::ActivateFailed);
        CHECK_EQ(s.port.phase(), IghPhase::Idle);
        CHECK(s.bus.released);
        CHECK_EQ(s.bus.sendCount, 0);
    }

    // 9. 激活后复核域大小；过小则回滚
    {
        Session s;
        s.bus.forcedOffset = 20;
        s.bus.domainBytes = 16;
        CHECK_ST(s.port.prepare(kOwner, validConfig(), s.api), IghStatus::Ok);
        auto b = validBinding(20, 16);
        CHECK_ST(s.port.bindPdo(kOwner, &b, 1), IghStatus::Ok);
        CHECK(!s.port.domainSizeKnown());
        CHECK_EQ(s.port.domainSize(), 0u);
        CHECK_ST(s.port.activate(kOwner), IghStatus::DomainTooSmall);
        CHECK_EQ(s.port.phase(), IghPhase::Idle);
        CHECK(s.bus.released);
        CHECK_EQ(s.bus.deactivateCount, 1);
        CHECK(!s.port.domainSizeKnown());
    }
    {
        Session s;
        s.bus.domainBytes = 32;
        CHECK(bringToActive(s));
        CHECK(s.port.domainSizeKnown());
        CHECK_EQ(s.port.domainSize(), 32u);
        CHECK_EQ(s.port.bindingCount(), 1u);
        CHECK_EQ(s.port.bindings()[0].byteOffset, 0);
    }

    // 10. 未激活零发送
    {
        Session s;
        auto b = validBinding();
        CHECK(bringToBound(s, &b, 1));
        CHECK_ST(s.port.queueSend(kOwner), IghStatus::SendRejected);
        CHECK_EQ(s.bus.sendCount, 0);
        CHECK_EQ(s.bus.queueCount, 0);
        IghInputFrame frame{};
        CHECK_ST(s.port.inputState(kOwner, frame), IghStatus::NotActivated);
        CHECK(!frame.feedbackValid);
    }

    // 11. 释放幂等
    {
        Session s;
        CHECK_ST(s.port.release(kOwner), IghStatus::Ok);
        CHECK_ST(s.port.release(kOther), IghStatus::Ok);
        CHECK(bringToActive(s));
        CHECK_ST(s.port.release(kOwner), IghStatus::WrongPhase);
        CHECK_EQ(s.port.phase(), IghPhase::Active);
        CHECK_ST(s.port.stop(kOwner), IghStatus::StopIssued);
        CHECK_EQ(s.port.phase(), IghPhase::Stopped);
        CHECK_EQ(s.bus.deactivateCount, 1);
        CHECK_ST(s.port.stop(kOwner), IghStatus::StopIssued);
        CHECK_EQ(s.bus.deactivateCount, 1);
        CHECK_ST(s.port.release(kOwner), IghStatus::Ok);
        CHECK_EQ(s.bus.releaseCount, 1);
        CHECK_EQ(s.port.phase(), IghPhase::Idle);
        CHECK_ST(s.port.release(kOwner), IghStatus::Ok);
        CHECK_EQ(s.bus.releaseCount, 1);
    }

    // 12. owner 误用
    {
        Session s;
        CHECK(bringToActive(s));
        auto b = validBinding();
        CHECK_ST(s.port.bindPdo(kOther, &b, 1), IghStatus::NotOwner);
        CHECK_ST(s.port.activate(kOther), IghStatus::NotOwner);
        CHECK_ST(s.port.receive(kOther), IghStatus::NotOwner);
        CHECK_ST(s.port.queueSend(kOther), IghStatus::NotOwner);
        CHECK_ST(s.port.stop(kOther), IghStatus::NotOwner);
        CHECK_ST(s.port.release(kOther), IghStatus::NotOwner);
        CHECK_EQ(s.port.phase(), IghPhase::Active);
        CHECK_EQ(s.bus.sendCount, 0);
        CHECK(s.port.processImage(kOther) == nullptr);
        CHECK(s.port.processImage(kOwner) != nullptr);
    }

    // 13. 正常周期：接收后才可声明反馈有效；零缓冲在接收前无效
    {
        Session s;
        CHECK(bringToActive(s));
        auto *image = s.port.processImage(kOwner);
        CHECK(image != nullptr);
        CHECK_EQ(image[0], 0);
        IghInputFrame frame{};
        CHECK_ST(s.port.inputState(kOwner, frame), IghStatus::FeedbackInvalid);
        CHECK(!frame.feedbackValid);
        CHECK(frame.data != nullptr); // 指针可诊断，但不得当实测
        CHECK_ST(s.port.receive(kOwner), IghStatus::Ok);
        CHECK_ST(s.port.inputState(kOwner, frame), IghStatus::Ok);
        CHECK(frame.feedbackValid);
        CHECK(frame.receivedThisCycle);
        CHECK(frame.domainStateValid);
        CHECK_EQ(frame.domain.wcState, 2u);
        CHECK_ST(s.port.queueSend(kOwner), IghStatus::Ok);
        CHECK_EQ(s.bus.sendCount, 1);
        // 工作计数不完整：反馈无效
        s.bus.wcState = 1;
        CHECK_ST(s.port.receive(kOwner), IghStatus::Ok);
        CHECK_ST(s.port.inputState(kOwner, frame), IghStatus::FeedbackInvalid);
        CHECK(!frame.feedbackValid);
        s.bus.wcState = 0;
        CHECK_ST(s.port.receive(kOwner), IghStatus::Ok);
        CHECK_ST(s.port.inputState(kOwner, frame), IghStatus::FeedbackInvalid);
    }

    // 14. 接收失败可诊断，且不冒充有效反馈
    {
        Session s;
        CHECK(bringToActive(s));
        s.bus.failReceive = true;
        IghInputFrame frame{};
        CHECK_ST(s.port.receive(kOwner), IghStatus::ReceiveFailed);
        CHECK_ST(s.port.inputState(kOwner, frame), IghStatus::FeedbackInvalid);
        CHECK(!frame.feedbackValid);
        CHECK_EQ(s.bus.sendCount, 0);
    }

    // 15. 不完整API拒绝
    {
        Session s;
        auto api = s.api;
        api.registerPdoEntry = nullptr;
        CHECK_ST(s.port.prepare(kOwner, validConfig(), api), IghStatus::IncompleteApi);
        CHECK_EQ(s.bus.requestCount, 0);
        api = s.api;
        api.verifySlaveIdentity = nullptr;
        CHECK_ST(s.port.prepare(kOwner, validConfig(), api), IghStatus::IncompleteApi);
    }

    // 16. 停止不写控制字、不声称安全停止；之后零发送
    {
        Session s;
        CHECK(bringToActive(s));
        auto *image = s.port.processImage(kOwner);
        image[0] = 0x0F; // 调用方影子，端口不得在stop时改写或据此宣称使能/停机
        image[1] = 0x00;
        CHECK_ST(s.port.stop(kOwner), IghStatus::StopIssued);
        CHECK(s.port.lastStatus() != IghStatus::Ok); // 明确不是普通Ok
        CHECK_EQ(s.port.lastStatus(), IghStatus::StopIssued);
        CHECK(s.port.processImage(kOwner) == nullptr);
        CHECK_ST(s.port.queueSend(kOwner), IghStatus::SendRejected);
        CHECK_EQ(s.bus.sendCount, 0);
        CHECK_EQ(s.bus.deactivateCount, 1);
        CHECK_EQ(s.bus.image[0], 0x0F); // 端口未改控制字
    }

    // 17. 过程映像写输出后，inputState仍只在receive+完整WC后有效（不把命令当反馈）
    {
        Session s;
        CHECK(bringToActive(s));
        auto *image = s.port.processImage(kOwner);
        image[0] = 0xAA;
        image[1] = 0xBB;
        IghInputFrame frame{};
        CHECK_ST(s.port.inputState(kOwner, frame), IghStatus::FeedbackInvalid);
        CHECK(!frame.feedbackValid);
        CHECK_ST(s.port.queueSend(kOwner), IghStatus::Ok);
        CHECK_ST(s.port.inputState(kOwner, frame), IghStatus::FeedbackInvalid);
        CHECK_ST(s.port.receive(kOwner), IghStatus::Ok);
        CHECK_ST(s.port.inputState(kOwner, frame), IghStatus::Ok);
        CHECK(frame.feedbackValid);
        CHECK_EQ(frame.data[0], 0xAA); // fake总线共用映像；有效性来自WC/接收，而非数值本身
    }

    std::cout << "PASS " << checks << " checks\n";
    return 0;
}
