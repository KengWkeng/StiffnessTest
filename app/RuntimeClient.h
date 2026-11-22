#pragma once
#include "bench/Protocol.h"
#include <QObject>
#include <QString>
#include <QTimer>

class QSocketNotifier;
// GUI只提交任务级命令。QTimer仅表示GUI进度与续租，不驱动服务的周期。
class RuntimeClient final : public QObject {
    Q_OBJECT
  public:
    explicit RuntimeClient(QObject *parent = nullptr);
    ~RuntimeClient() override;
    bool open(const QString &socketPath);
    void close();
    bool ready() const {
        return fd_ >= 0 && session_ != 0;
    }
    bool busy() const {
        return state_ == bench::State::Running || state_ == bench::State::Stopping;
    }
    bool move(int axis, double targetM);
    void stop();
    void resetFault();
  signals:
    void statusChanged(double positionM, double velocityMps, int state, int reason);
    void message(const QString &text);
    void disconnected();

  private:
    bool send(bench::Message m);
    void receive();
    int fd_ = -1;
    QSocketNotifier *notifier_ = nullptr;
    QTimer heartbeat_;
    std::uint64_t session_ = 0, generation_ = 0, sequence_ = 0, progress_ = 0;
    bench::State state_ = bench::State::Ready;
};
