#ifndef OFFLINEMOTIONBACKEND_H
#define OFFLINEMOTIONBACKEND_H

#include "HardwareInventory.h"
#include "StiffnessMotionBridge.h"
#include "motion/planner.h"
#include <QByteArray>
#include <QMap>
#include <QVector>
#include <memory>

// 模拟是显式选择的软件提交协议，不是运行时反馈或硬件运动许可。
enum class OfflineMotionMode { Disabled, ExplicitSimulation };
struct OfflineMotionResult {
    QString source = QStringLiteral("DISABLED");
    QByteArray configurationSha256;
    motion::CommandId commandId{};
    motion::SessionEpoch sessionEpoch{};
    motion::CommandState state = motion::CommandState::Rejected;
    motion::Result result = motion::Result::err(motion::Status::InvalidArgument, "Simulation not selected");
    QVector<motion::TrajectorySegment> trajectories;
    QVector<double> simulatedEndpointsMm;
    bool hardwareFeedbackValid = false;
    bool synchronizedTiming = false; // 双轴票据原子提交，不谎称实现周期时间同步。
};
Q_DECLARE_METATYPE(OfflineMotionResult)

// 单一串行owner独占内部bridge；submit/cancel一次一个信封并同步消费其唯一回执。
// 不得旁路注入raw service/client命令或并发调用；raw service使用方须自行持续排空全部回执。
class OfflineMotionBackend {
public:
    OfflineMotionBackend();
    ~OfflineMotionBackend();
    // GUI专用虚拟拍路径，与旧数学票据API使用不同service，禁止混用同步ack。
    bool openPlayback(const HardwareInventory &, QString &error);
    bool playbackEnabled() const;
    bool playbackBusy() const;
    int playbackPeriodMs() const;
    double playbackPositionMm() const;
    OfflineMotionResult startPlayback(const HardwareInventory &, int axis, double targetMm);
    OfflineMotionResult tickPlayback(const HardwareInventory &);
    OfflineMotionResult stopPlayback();
    void closePlayback();
    void selectMode(OfflineMotionMode mode);
    bool isSimulation() const;
    // 每次提交都要显式给出合成起点；绑定配置快照，提交后即消费，绝不从旧缓存取0。
    bool setStarts(const HardwareInventory &inventory, const QMap<int, double> &startsMm);
    OfflineMotionResult submit(const HardwareInventory &inventory, const QVector<int> &axes, double targetMm);
    OfflineMotionResult completeSimulation(const HardwareInventory &inventory);
    OfflineMotionResult cancel();
    motion::Result rotateSimulationSession();
    void injectTransitionFailureForTest(motion::CommandState state)
    { m_bridge.service().table().injectTransitionFailureForTest(state); }
    bool coreStateForTest(motion::CommandState *state)
    { return m_bridge.service().table().find(m_current.commandId, state, nullptr); }
    static QByteArray fingerprint(const HardwareInventory &inventory);
private:
    OfflineMotionResult reject(const char *reason) const;
    motion::Result acknowledge(motion::CommandId id, motion::CycleId cycle);
    struct TickPlayback;
    std::unique_ptr<TickPlayback> m_playback;
    OfflineMotionMode m_mode = OfflineMotionMode::Disabled;
    stiffness::StiffnessMotionBridge m_bridge;
    QMap<int, double> m_starts;
    QByteArray m_startConfiguration;
    OfflineMotionResult m_current;
    quint64 m_nextId = 1;
    quint64 m_cycle = 0;
};
#endif // OFFLINEMOTIONBACKEND_H
