#include "RuntimeClient.h"
#include "bench/Runtime.h"
#include <QSocketNotifier>
#include <cerrno>
#include <cmath>
#include <cstring>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

RuntimeClient::RuntimeClient(QObject *parent) : QObject(parent) {
    heartbeat_.setInterval(100); // fake配置租约600ms；生产应从握手协商配置，本版仅离线。
    connect(&heartbeat_, &QTimer::timeout, this, [this] {
        bench::Message m;
        m.op = bench::Op::Renew;
        m.progress = ++progress_;
        send(m);
    });
}
RuntimeClient::~RuntimeClient() {
    close();
}
bool RuntimeClient::open(const QString &path) {
    close();
    const auto encoded = path.toUtf8();
    if (encoded.isEmpty() || encoded.size() >= int(sizeof(sockaddr_un::sun_path))) {
        emit message("运行时socket路径无效");
        return false;
    }
    fd_ = ::socket(AF_UNIX, SOCK_SEQPACKET | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
    sockaddr_un addr{};
    addr.sun_family = AF_UNIX;
    std::memcpy(addr.sun_path, encoded.constData(), encoded.size() + 1);
    if (fd_ < 0 || ::connect(fd_, reinterpret_cast<sockaddr *>(&addr), sizeof(addr))) {
        close();
        emit message("独立运行时连接失败，不回退到本地模拟或真实设备");
        return false;
    }
    notifier_ = new QSocketNotifier(fd_, QSocketNotifier::Read, this);
    connect(notifier_, &QSocketNotifier::activated, this, [this] { receive(); });
    bench::Message hello;
    hello.op = bench::Op::Hello;
    return send(hello);
}
void RuntimeClient::close() {
    heartbeat_.stop();
    if (notifier_) {
        notifier_->setEnabled(false);
        delete notifier_;
        notifier_ = nullptr;
    }
    if (fd_ >= 0) {
        ::close(fd_);
        fd_ = -1;
    }
    session_ = generation_ = sequence_ = progress_ = 0;
}
bool RuntimeClient::send(bench::Message m) {
    if (fd_ < 0)
        return false;
    m.session = session_;
    m.generation = generation_;
    m.sequence = ++sequence_;
    m.stampNs = bench::monotonicNs();
    const auto p = bench::encode(m);
    if (::send(fd_, p.data(), p.size(), MSG_DONTWAIT | MSG_NOSIGNAL) != ssize_t(p.size())) {
        close();
        emit message("运行时通信不可写，停止续租；实际停机由服务独立处理");
        emit disconnected();
        return false;
    }
    return true;
}
void RuntimeClient::receive() {
    for (unsigned i = 0; i < 32 && fd_ >= 0; ++i) {
        bench::Packet p{};
        const auto n = ::recv(fd_, p.data(), p.size(), MSG_DONTWAIT | MSG_TRUNC);
        if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK))
            break;
        bench::Message m;
        if (n != ssize_t(p.size()) || !bench::decode(p, m)) {
            close();
            emit message("运行时断开或协议错误；不声称设备已停止");
            emit disconnected();
            return;
        }
        if (!session_) {
            if (m.op != bench::Op::Reply || m.sequence != 1 ||
                m.a != std::uint64_t(bench::Code::Ok) || !m.session || !m.generation)
                continue;
            session_ = m.session;
            generation_ = m.generation;
            heartbeat_.start();
            bench::Message renew;
            renew.op = bench::Op::Renew;
            renew.progress = ++progress_;
            send(renew);
            emit message("已连接独立FAKE运行时，hardwareFeedbackValid=false；非硬件闭环");
        }
        if (m.session != session_ || m.generation != generation_)
            continue;
        if (m.op == bench::Op::Status) {
            state_ = bench::State(m.a);
            emit statusChanged(bench::number(m.c), bench::number(m.d), int(m.a), int(m.b));
        } else if (m.op == bench::Op::Reply && m.a != std::uint64_t(bench::Code::Ok))
            emit message(QString("运行时回执 command=%1 code=%2（参考结束不是实测到位）")
                             .arg(m.sequence)
                             .arg(m.a));
    }
}
bool RuntimeClient::move(int axis, double targetM) {
    if (!ready() || axis != 0 || !std::isfinite(targetM))
        return false;
    bench::Message m;
    m.op = bench::Op::Move;
    m.a = bench::bits(targetM);
    m.b = axis;
    return send(m);
}
void RuntimeClient::stop() {
    if (ready()) {
        bench::Message m;
        m.op = bench::Op::Stop;
        send(m);
    }
}
void RuntimeClient::resetFault() {
    if (ready()) {
        bench::Message m;
        m.op = bench::Op::Reset;
        send(m);
    }
}
