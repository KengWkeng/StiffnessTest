#include "bench/Runtime.h"
#include <QCoreApplication>
#include <QFile>
#include <QJsonDocument>
#include <QJsonObject>
#include <QJsonParseError>
#include <algorithm>
#include <cerrno>
#include <cmath>
#include <csignal>
#include <cstring>
#include <fcntl.h>
#include <fstream>
#include <iostream>
#include <poll.h>
#include <stdexcept>
#include <sys/file.h>
#include <sys/random.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <thread>
#include <unistd.h>

using namespace bench;
namespace {
volatile sig_atomic_t exiting = 0;
void onSignal(int) {
    exiting = 1;
}
struct Fd {
    int fd = -1;
    ~Fd() {
        if (fd >= 0)
            close(fd);
    }
    Fd() = default;
    Fd(const Fd &) = delete;
    Fd &operator=(const Fd &) = delete;
};
Settings readSettings(const QString &path) {
    QFile f(path);
    if (!f.open(QIODevice::ReadOnly) || f.size() > 65536)
        throw std::runtime_error("配置不可读或过大");
    QJsonParseError err{};
    auto doc = QJsonDocument::fromJson(f.readAll(), &err);
    if (err.error != QJsonParseError::NoError || !doc.isObject())
        throw std::runtime_error("JSON配置格式错误");
    const auto o = doc.object();
    if (o.value("schemaVersion").toInt() != 2 || o.value("backend").toString() != "fake")
        throw std::runtime_error("首版仅支持显式fake配置；真实硬件禁止启用");
    auto val = [&](const char *key, double lo, double hi) {
        auto x = o.value(key);
        double v = x.toDouble(NAN);
        if (!x.isDouble() || !std::isfinite(v) || v < lo || v > hi)
            throw std::runtime_error(std::string("配置无效: ") + key);
        return v;
    };
    Settings s;
    s.periodNs = std::uint64_t(val("periodUs", 100, 100000) * 1000);
    s.leaseNs = std::uint64_t(val("leaseMs", 10, 10000) * 1000000);
    s.stopTimeoutNs = std::uint64_t(val("stopTimeoutMs", 10, 10000) * 1000000);
    s.maxLatenessNs = std::uint64_t(val("maxLatenessUs", 1, 1000000) * 1000);
    s.limits.qMin.v = val("qMinM", -1000, 1000);
    s.limits.qMax.v = val("qMaxM", -1000, 1000);
    s.limits.vmax.v = val("vMaxMps", 1e-9, 100);
    s.limits.amax.v = val("aMaxMps2", 1e-9, 1000);
    s.limits.jmax.v = val("jMaxMps3", 1e-9, 100000);
    if (!o.value("requireRealtime").isBool())
        throw std::runtime_error("requireRealtime必须显式为bool");
    s.realtimeRequired = o.value("requireRealtime").toBool();
    const double priority = val("fifoPriority", 0, 99);
    if (priority != std::floor(priority) || (s.realtimeRequired && priority < 1))
        throw std::runtime_error("实时调度优先级无效");
    s.realtimePriority = int(priority);
    s.initialPosition = val("initialPositionM", s.limits.qMin.v, s.limits.qMax.v);
    if (s.limits.qMin.v >= s.limits.qMax.v || s.leaseNs < 3 * s.periodNs)
        throw std::runtime_error("配置上下界或租约/周期关系无效");
    const auto kind = o.value("planner").toString();
    if (kind != "sCurve" && kind != "trapezoid")
        throw std::runtime_error("未知规划类型");
    s.planner = kind == "sCurve" ? motion::PlannerKind::SCurve : motion::PlannerKind::Trapezoid;
    return s;
}
Message statusOf(const Snapshot &s, std::uint64_t session) {
    Message m;
    m.op = Op::Status;
    m.session = session;
    m.generation = s.generation;
    m.stampNs = s.now;
    m.progress = s.cycle;
    m.a = std::uint64_t(s.state);
    m.b = std::uint64_t(s.reason);
    m.c = bits(s.position);
    m.d = bits(s.velocity);
    m.e = s.cycle;
    return m;
}
bool sendPacket(int fd, const Message &m) {
    const auto p = encode(m);
    return send(fd, p.data(), p.size(), MSG_DONTWAIT | MSG_NOSIGNAL) == ssize_t(p.size());
}
} // namespace
int main(int argc, char **argv) {
    QCoreApplication app(argc, argv);
    const auto args = app.arguments();
    if (args.size() != 5 || args[1] != "--fake" || args[3] != "--socket") {
        std::cerr
            << "Usage: ethercat-runtime --fake config.json --socket "
               "/absolute/private-directory/runtime.sock\n真实IgH运行尚未开放；不访问硬件。\n";
        return 2;
    }
    try {
        const auto settings = readSettings(args[2]);
        const auto path = args[4].toStdString();
        if (path.empty() || path[0] != '/' || path.size() >= sizeof(sockaddr_un::sun_path))
            throw std::runtime_error("socket路径必须绝对且不过长");
        const auto dir = path.substr(0, path.rfind('/'));
        struct stat ds{};
        if (lstat(dir.c_str(), &ds) || !S_ISDIR(ds.st_mode) || ds.st_uid != geteuid() ||
            (ds.st_mode & 0077))
            throw std::runtime_error("socket父目录须为当前用户独占目录(mode 0700)");
        umask(0077);
        Fd lock;
        lock.fd = open((path + ".lock").c_str(), O_CREAT | O_RDWR | O_NOFOLLOW | O_CLOEXEC, 0600);
        if (lock.fd < 0 || flock(lock.fd, LOCK_EX | LOCK_NB))
            throw std::runtime_error("服务实例已存在或锁不可用");
        struct stat old{};
        if (!lstat(path.c_str(), &old)) {
            if (!S_ISSOCK(old.st_mode) || old.st_uid != geteuid())
                throw std::runtime_error("拒绝覆盖非本用户socket");
            if (unlink(path.c_str()))
                throw std::runtime_error("无法移除旧socket");
        }
        Fd server;
        server.fd = socket(AF_UNIX, SOCK_SEQPACKET | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
        sockaddr_un addr{};
        addr.sun_family = AF_UNIX;
        std::memcpy(addr.sun_path, path.c_str(), path.size() + 1);
        if (server.fd < 0 || bind(server.fd, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) ||
            listen(server.fd, 4))
            throw std::runtime_error("socket绑定失败");
        std::uint64_t session = 0;
        if (getrandom(&session, sizeof(session), 0) != sizeof(session) || !session)
            throw std::runtime_error("无法创建会话");
        Shared shared;
        Runtime runtime(settings, shared, session);
        std::thread rt([&] { runtime.run(settings.realtimeRequired); });
        // RAII只用于正常异常展开，不当作崩溃安全保证。
        struct Join {
            Shared &s;
            std::thread &t;
            ~Join() {
                s.quit.store(true, std::memory_order_release);
                if (t.joinable())
                    t.join();
            }
        } join{shared, rt};
        std::signal(SIGINT, onSignal);
        std::signal(SIGTERM, onSignal);
        Fd client;
        std::uint64_t generation = 0, lastSeq = 0, lastProgress = 0;
        Snapshot latest;
        latest.position = settings.initialPosition;
        std::ofstream log(path + ".csv", std::ios::out | std::ios::trunc);
        if (!log)
            throw std::runtime_error("后台日志打开失败");
        log << "source,monotonic_ns,cycle,generation,state,reason,position_m,velocity_mps,raw0,"
               "raw1,hardware_feedback_valid,dropped_telemetry,max_late_ns\n";
        auto disconnect = [&] {
            if (client.fd >= 0) {
                close(client.fd);
                client.fd = -1;
                shared.stop.request.store(std::uint64_t(Code::Disconnected),
                                          std::memory_order_release);
            }
            lastSeq = lastProgress = 0;
        };
        auto reply = [&](const Message &request, Code code) {
            auto m = statusOf(latest, session);
            m.op = Op::Reply;
            m.generation = generation;
            m.sequence = request.sequence;
            m.a = std::uint64_t(code);
            m.b = std::uint64_t(latest.state);
            if (client.fd >= 0 && !sendPacket(client.fd, m))
                disconnect();
        };
        const auto startupDeadline = monotonicNs() + 2000000000ULL;
        while (!shared.initialized.load(std::memory_order_acquire) &&
               !shared.startupFailed.load(std::memory_order_acquire) &&
               monotonicNs() < startupDeadline)
            poll(nullptr, 0, 1);
        if (!shared.initialized.load(std::memory_order_acquire))
            throw std::runtime_error("周期线程初始化或实时权限检查失败，拒绝进入可运行状态");
        std::cout << "FAKE_ONLY socket=" << path << " session=" << session
                  << " realtime_scheduling=" << (settings.realtimeRequired ? "FIFO" : "false")
                  << " hardware_feedback_valid=false\n"
                  << std::flush;
        std::uint64_t lastPublish = 0;
        while (!exiting && !shared.startupFailed.load(std::memory_order_acquire)) {
            pollfd fds[2] = {{server.fd, POLLIN, 0}, {client.fd, POLLIN, 0}};
            const auto rc = poll(fds, 2, 5);
            if (rc < 0 && errno != EINTR)
                throw std::runtime_error("poll失败");
            if (fds[0].revents & POLLIN) {
                const int fd = accept4(server.fd, nullptr, nullptr, SOCK_NONBLOCK | SOCK_CLOEXEC);
                if (fd >= 0) {
                    ucred cred{};
                    socklen_t n = sizeof(cred);
                    if (client.fd >= 0 || getsockopt(fd, SOL_SOCKET, SO_PEERCRED, &cred, &n) ||
                        cred.uid != geteuid())
                        close(fd);
                    else {
                        client.fd = fd;
                        ++generation;
                        shared.generation.store(generation, std::memory_order_release);
                        lastSeq = lastProgress = 0;
                    }
                }
            }
            if (client.fd >= 0 && (fds[1].revents & (POLLHUP | POLLERR | POLLNVAL)))
                disconnect();
            if (client.fd >= 0 && (fds[1].revents & POLLIN))
                for (unsigned count = 0; count < 8 && client.fd >= 0; ++count) {
                    Packet p{};
                    const auto n = recv(client.fd, p.data(), p.size(), MSG_DONTWAIT | MSG_TRUNC);
                    if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK))
                        break;
                    if (n <= 0) {
                        disconnect();
                        break;
                    }
                    Message m;
                    if (n != ssize_t(wireSize) || !decode(p, m)) {
                        disconnect();
                        break;
                    }
                    const auto now = monotonicNs();
                    if (m.op == Op::Hello) {
                        if (lastSeq) {
                            reply(m, Code::Sequence);
                            continue;
                        }
                        lastSeq = m.sequence;
                        reply(m, Code::Ok);
                        continue;
                    }
                    if (m.session != session || m.generation != generation) {
                        reply(m, Code::Session);
                        continue;
                    }
                    if (m.sequence <= lastSeq) {
                        reply(m, Code::Sequence);
                        continue;
                    }
                    lastSeq = m.sequence;
                    if (m.stampNs > now || now - m.stampNs >= settings.leaseNs) {
                        reply(m, Code::Expired);
                        continue;
                    }
                    if (m.op == Op::Renew) {
                        if (!m.progress || m.progress <= lastProgress) {
                            reply(m, Code::Sequence);
                            continue;
                        }
                        const Renewal r{generation, m.stampNs + settings.leaseNs};
                        if (!shared.renewals.push(r)) {
                            reply(m, Code::QueueFull);
                            continue;
                        }
                        lastProgress = m.progress;
                        reply(m, Code::Ok);
                    } else if (m.op == Op::Query) {
                        auto st = statusOf(latest, session);
                        st.sequence = m.sequence;
                        if (!sendPacket(client.fd, st))
                            disconnect();
                    } else if (m.op == Op::Stop) {
                        shared.stop.request.store(std::uint64_t(Code::Stopped),
                                                  std::memory_order_release);
                        reply(m, Code::Ok);
                    } else if (m.op == Op::Goodbye) {
                        reply(m, Code::Ok);
                        disconnect();
                    } else if (m.op == Op::Move || m.op == Op::Reset) {
                        Command command;
                        command.message = m;
                        command.cancellationEpoch =
                            shared.cancellationEpoch.load(std::memory_order_acquire);
                        if (m.op == Op::Move) {
                            const double target = number(m.a);
                            if (m.b != 0 || !std::isfinite(target)) {
                                reply(m, Code::Invalid);
                                continue;
                            }
                            motion::PlanRequest request;
                            request.kind = settings.planner;
                            request.start.q.v = latest.position;
                            request.end.q.v = target;
                            request.limits = settings.limits;
                            request.configGeneration.value = 1;
                            auto prepared = motion::prepareTrajectory(request);
                            if (!prepared.result.isOk()) {
                                reply(m, Code::Invalid);
                                continue;
                            }
                            command.segment = prepared.segment;
                        }
                        if (!shared.commands.push(command))
                            reply(m, Code::QueueFull);
                    } else
                        reply(m, Code::Invalid);
                }
            Message receipt{};
            for (unsigned i = 0; i < 64 && shared.receipts.pop(receipt); ++i)
                if (client.fd >= 0 && receipt.generation == generation &&
                    !sendPacket(client.fd, receipt))
                    disconnect();
            Snapshot snap{};
            for (unsigned i = 0; i < 32 && shared.snapshots.pop(snap); ++i)
                latest = snap;
            const auto now = monotonicNs();
            if (now - lastPublish >= 20000000ULL) {
                lastPublish = now;
                log << "FAKE," << latest.now << ',' << latest.cycle << ',' << latest.generation
                    << ',' << std::uint32_t(latest.state) << ',' << std::uint32_t(latest.reason)
                    << ',' << latest.position << ',' << latest.velocity << ',' << latest.raw0 << ','
                    << latest.raw1 << ",false," << latest.droppedTelemetry << ','
                    << latest.maxLateNs << '\n';
                log.flush();
                if (!log)
                    throw std::runtime_error("日志写入失败");
                if (client.fd >= 0 && !sendPacket(client.fd, statusOf(latest, session)))
                    disconnect();
            }
        }
        // 正常退出先请求fake受控停止并等待模型确认；本版本不含硬件资源。
        shared.stop.request.store(std::uint64_t(Code::Stopped), std::memory_order_release);
        const auto limit = monotonicNs() + settings.stopTimeoutNs;
        while (monotonicNs() < limit) {
            Snapshot snap{};
            while (shared.snapshots.pop(snap))
                latest = snap;
            if (latest.state != State::Running && latest.state != State::Stopping)
                break;
            poll(nullptr, 0, 2);
        }
        disconnect();
        unlink(path.c_str());
        return shared.startupFailed.load() ? 3 : 0;
    } catch (const std::exception &e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
