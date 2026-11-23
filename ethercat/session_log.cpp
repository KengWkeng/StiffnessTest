#include "session_log.h"

#include <QByteArray>
#include <QDateTime>
#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QMutex>
#include <QMutexLocker>
#include <QString>
#include <QtGlobal>

#include <atomic>
#include <cstdio>
#include <cstring>
#include <ctime>

#include <time.h>
#include <sys/stat.h>
#include <errno.h>

namespace {

constexpr int kRtCap = 256;
constexpr qint64 kMaxFile = 8ll * 1024 * 1024;
constexpr int kKeepFiles = 8;

RtEvent g_rt[kRtCap];
std::atomic<uint32_t> g_rt_w{0};
std::atomic<uint32_t> g_rt_r{0};
std::atomic<uint64_t> g_drops{0};

QMutex g_mu;
QFile* g_file = nullptr;
QString g_path;
QString g_dir;
bool g_started = false;
int g_part = 1;
QByteArray g_header;

const char* sev_name(LogSev s)
{
    switch (s) {
    case LOG_WARN: return "WARN";
    case LOG_ERROR: return "ERROR";
    default: return "INFO";
    }
}

QStringList session_files(const QString& dir)
{
    QDir d(dir);
    QStringList names = d.entryList(QStringList() << "stiffness-*.log", QDir::Files, QDir::Name);
    QStringList out;
    for (const QString& n : names) out.push_back(d.filePath(n));
    return out;
}

void prune_old(const QString& dir)
{
    QStringList files = session_files(dir);
    while (files.size() > kKeepFiles) {
        QFile::remove(files.front());
        files.pop_front();
    }
}

bool open_file_locked()
{
    if (g_file) {
        g_file->close();
        delete g_file;
        g_file = nullptr;
    }
    QDir().mkpath(g_dir);
    prune_old(g_dir);
    g_file = new QFile(g_path);
    if (!g_file->open(QIODevice::WriteOnly | QIODevice::Append | QIODevice::Text)) {
        delete g_file;
        g_file = nullptr;
        return false;
    }
    return true;
}

void rotate_locked()
{
    if (!g_file) return;
    g_file->close();
    delete g_file;
    g_file = nullptr;
    ++g_part;
    QString base = g_path;
    if (base.endsWith(".log")) base.chop(4);
    /* 去掉已有的 -partN */
    int idx = base.lastIndexOf("-part");
    if (idx > 0) base = base.left(idx);
    g_path = QString("%1-part%2.log").arg(base).arg(g_part);
    open_file_locked();
    if (g_file && !g_header.isEmpty()) g_file->write(g_header);
}

void write_line_locked(const QByteArray& line)
{
    if (!g_file) return;
    if (g_file->size() + line.size() > kMaxFile) rotate_locked();
    if (!g_file) return;
    if (g_file->write(line) < 0) return;
    g_file->flush();
}

QByteArray format_ordinary(LogSev sev, const char* component, const char* device, const char* text, uint64_t mono)
{
    char cst[40];
    stiffness_format_cst(cst, sizeof cst);
    QByteArray out;
    out += cst;
    out += " mono_ns=";
    out += QByteArray::number(mono);
    out += ' ';
    out += sev_name(sev);
    out += ' ';
    out += (component && component[0]) ? component : "-";
    out += ' ';
    out += (device && device[0]) ? device : "-";
    out += " ";
    out += (text ? text : "");
    out += '\n';
    return out;
}

void write_rt_locked(const RtEvent& ev)
{
    char text[160];
    switch (ev.kind) {
    case RT_WKC:
        std::snprintf(text, sizeof text, "WKC wc=%u expected=%u state=%u", ev.a, ev.b, ev.c);
        break;
    case RT_CYCLE_SUMMARY:
        std::snprintf(text, sizeof text,
                      "周期统计 n=%u wkc_ok=%u wkc_bad=%u late=%u worst_us=%d drops=%u",
                      ev.a, ev.b, ev.c, ev.d, ev.i0, (unsigned)(rt_log_drops() > 0xffffffffu ? 0xffffffffu : rt_log_drops()));
        break;
    case RT_CMD_ACK:
        std::snprintf(text, sizeof text, "命令 seq=%u ack=%u epoch=%u axis_mask=%u %s",
                      ev.a, ev.b, ev.c, ev.d, ev.text);
        break;
    case RT_INVALID_SAMPLE:
        std::snprintf(text, sizeof text, "无效样本 code=%u %s", ev.a, ev.text);
        break;
    case RT_AL_STATE:
        std::snprintf(text, sizeof text, "站态 ring=%u al=0x%02x operational=%u online=%u",
                      ev.a, ev.b, ev.c, ev.d);
        break;
    case RT_SDO:
        std::snprintf(text, sizeof text, "SDO index=0x%04x sub=%u abort=0x%08x rc=%d %s",
                      ev.a, ev.b, (unsigned)ev.i0, (int)ev.c, ev.text);
        break;
    default:
        std::snprintf(text, sizeof text, "%s", ev.text);
        break;
    }
    write_line_locked(format_ordinary((LogSev)ev.sev, "cycle", ev.text[0] ? ev.text : "-", text, ev.mono_ns));
}

} // namespace

uint64_t stiffness_mono_ns()
{
    timespec ts{};
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ull + (uint64_t)ts.tv_nsec;
}

void stiffness_format_cst(char* buf, size_t n)
{
    if (!buf || n == 0) return;
    /* Asia/Shanghai 固定 UTC+8，不依赖可能未装的 tzdata 名称。 */
    timespec ts{};
    clock_gettime(CLOCK_REALTIME, &ts);
    time_t t = ts.tv_sec + 8 * 3600;
    struct tm tm{};
    gmtime_r(&t, &tm);
    int ms = (int)(ts.tv_nsec / 1000000);
    std::snprintf(buf, n, "%04d-%02d-%02d %02d:%02d:%02d.%03d CST",
                  tm.tm_year + 1900, tm.tm_mon + 1, tm.tm_mday,
                  tm.tm_hour, tm.tm_min, tm.tm_sec, ms);
}

bool rt_log_push(const RtEvent& ev)
{
    uint32_t w = g_rt_w.load(std::memory_order_relaxed);
    uint32_t r = g_rt_r.load(std::memory_order_acquire);
    if ((uint32_t)(w - r) >= (uint32_t)kRtCap) {
        g_drops.fetch_add(1, std::memory_order_relaxed);
        return false;
    }
    g_rt[w % kRtCap] = ev;
    g_rt_w.store(w + 1, std::memory_order_release);
    return true;
}

uint64_t rt_log_drops()
{
    return g_drops.load(std::memory_order_relaxed);
}

void session_log_start(const char* dir, const char* config_path, const char* version)
{
    QMutexLocker lock(&g_mu);
    QString d = dir && dir[0] ? QString::fromUtf8(dir) : QString();
    if (d.isEmpty()) {
        const char* env = std::getenv("STIFFNESS_LOG_DIR");
        d = (env && env[0]) ? QString::fromUtf8(env) : QString();
        if (d.isEmpty()) {
            const char* well = "/home/liumj/projects/StiffnessTest-ethercat-first/logs/sessions";
            if (QDir(well).exists() || QDir().mkpath(well))
                d = QString::fromUtf8(well);
            else
                d = QDir::current().absoluteFilePath("logs/sessions");
        }
    }
    g_dir = QDir(d).absolutePath();
    QDir().mkpath(g_dir);
    char cst[40];
    stiffness_format_cst(cst, sizeof cst);
    QString stamp = QString::fromLatin1(cst).remove(QChar(' ')).remove(QChar(':')).remove(QChar('.'));
    stamp.replace("CST", "");
    /* 20261122-204501123 */
    QString compact;
    for (char ch : QByteArray(cst)) {
        if (ch >= '0' && ch <= '9') compact += QChar(ch);
    }
    if (compact.size() >= 8) compact.insert(8, '-');
    g_path = g_dir + "/stiffness-" + compact + ".log";
    g_part = 1;
    g_started = open_file_locked();
    if (!g_started) return;
    QByteArray hdr;
    hdr += format_ordinary(LOG_INFO, "session", "-", "会话开始", stiffness_mono_ns());
    hdr += "  version=";
    hdr += (version && version[0]) ? version : "stiffness-ethercat-first";
    hdr += "\n  config=";
    hdr += (config_path && config_path[0]) ? config_path : "(尚未加载)";
    hdr += "\n  log=";
    hdr += g_path.toUtf8();
    hdr += "\n";
    g_header = hdr;
    write_line_locked(hdr);
}

void session_log_line(LogSev sev, const char* component, const char* device, const char* text)
{
    QMutexLocker lock(&g_mu);
    if (!g_started || !g_file) return;
    write_line_locked(format_ordinary(sev, component, device, text, stiffness_mono_ns()));
}

void session_log_drain()
{
    uint32_t r = g_rt_r.load(std::memory_order_relaxed);
    uint32_t w = g_rt_w.load(std::memory_order_acquire);
    uint64_t drops = g_drops.exchange(0, std::memory_order_relaxed);
    if (r == w && drops == 0) return;
    QMutexLocker lock(&g_mu);
    if (!g_started || !g_file) {
        g_rt_r.store(w, std::memory_order_release);
        return;
    }
    if (drops) {
        char buf[80];
        std::snprintf(buf, sizeof buf, "实时日志丢失 %llu 条", (unsigned long long)drops);
        write_line_locked(format_ordinary(LOG_WARN, "cycle", "-", buf, stiffness_mono_ns()));
    }
    while (r != w) {
        write_rt_locked(g_rt[r % kRtCap]);
        ++r;
    }
    g_rt_r.store(r, std::memory_order_release);
}

void session_log_close()
{
    session_log_drain();
    QMutexLocker lock(&g_mu);
    if (g_file) {
        write_line_locked(format_ordinary(LOG_INFO, "session", "-", "会话结束", stiffness_mono_ns()));
        g_file->close();
        delete g_file;
        g_file = nullptr;
    }
    g_started = false;
}

const char* session_log_path()
{
    static thread_local QByteArray hold;
    QMutexLocker lock(&g_mu);
    hold = g_path.toUtf8();
    return hold.constData();
}

const char* session_log_dir()
{
    static thread_local QByteArray hold;
    QMutexLocker lock(&g_mu);
    hold = g_dir.toUtf8();
    return hold.constData();
}

int session_log_started()
{
    QMutexLocker lock(&g_mu);
    return g_started ? 1 : 0;
}

static void qt_handler(QtMsgType type, const QMessageLogContext&, const QString& msg)
{
    LogSev sev = LOG_INFO;
    if (type == QtWarningMsg) sev = LOG_WARN;
    if (type == QtCriticalMsg || type == QtFatalMsg) sev = LOG_ERROR;
    session_log_line(sev, "qt", "-", qPrintable(msg));
    /* 保留 stderr，但不往界面写。 */
    std::fprintf(stderr, "%s\n", qPrintable(msg));
}

void session_log_qt_install()
{
    qInstallMessageHandler(qt_handler);
}
