#ifndef STIFFNESS_SESSION_LOG_H
#define STIFFNESS_SESSION_LOG_H

#include <cstdint>
#include <cstddef>

enum LogSev {
    LOG_INFO = 0,
    LOG_WARN = 1,
    LOG_ERROR = 2
};

enum RtEvKind : uint8_t {
    RT_WKC = 1,
    RT_CYCLE_SUMMARY = 2,
    RT_CMD_ACK = 3,
    RT_INVALID_SAMPLE = 4,
    RT_AL_STATE = 5,
    RT_NOTE = 6,
    RT_SDO = 7
};

struct RtEvent {
    uint64_t mono_ns = 0;
    uint32_t cycle = 0;
    uint8_t kind = 0;
    uint8_t sev = LOG_INFO;
    uint16_t a = 0;
    uint16_t b = 0;
    uint16_t c = 0;
    uint16_t d = 0;
    int32_t i0 = 0;
    char text[80] = {};
};

/* 普通线程：可写文件、可加锁。控制/周期线程禁止调用（除 session 启动前的初始化日志）。 */
void session_log_start(const char* dir, const char* config_path, const char* version);
void session_log_line(LogSev sev, const char* component, const char* device, const char* text);
void session_log_qt_install();
void session_log_drain();
void session_log_close();
const char* session_log_path();
const char* session_log_dir();
int session_log_started();

/* 实时安全：无分配、无锁、无文件、无 Qt。满时只增加丢失计数。 */
bool rt_log_push(const RtEvent& ev);
uint64_t rt_log_drops();

uint64_t stiffness_mono_ns();
void stiffness_format_cst(char* buf, size_t n);

#endif
