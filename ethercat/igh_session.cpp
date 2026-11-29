#include "igh_session.h"

#include "force_calib.h"
#include "pdo_profile.h"
#include "linear_runtime_load.h"
#include "safety_hooks.h"
#include "session_log.h"

#include <cstdio>
#include <cstring>

#if !defined(STIFFNESS_HAVE_IGH)

int igh_session_main(const AppJson&, IghHooks)
{
    return -2;
}

#else

#include <ecrt.h>
#include <sched.h>
#include <sys/mman.h>
#include <sys/ioctl.h>
#include <fcntl.h>
#include <time.h>
#include <errno.h>
#include <unistd.h>

namespace {

void set_phase(IghHooks& h, int phase)
{
    if (h.phase) h.phase->store(phase, std::memory_order_release);
}

void fail_reason(IghHooks& h, const char* text)
{
    if (h.fail_reason && h.fail_reason_n > 0 && text)
        std::snprintf(h.fail_reason, h.fail_reason_n, "%s", text);
}

bool hook_cancelled(const IghHooks& h)
{
    return !h.run || !h.run->load(std::memory_order_acquire);
}

uint64_t igh_mono_ns()
{
    timespec ts{};
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ull + (uint64_t)ts.tv_nsec;
}

void send_application_time(ec_master_t* master)
{
    if (master)
        ecrt_master_application_time(master, igh_mono_ns());
}

void log_both(IghHooks& h, LogSev sev, const char* dev, const char* text);

/* IgH 1.6.13 的 ecrt.h 没有在周期运行中请求从站 AL 状态的公开接口：
 * ecrt_slave_config_state() 只读，ecrt_master_deactivate() 会先停过程数据和
 * SYNC0，再把 requested_state 设为 PREOP。与 `ethercat states PREOP` 相同，
 * 使用 ioctl EC_IOCTL_SLAVE_STATE（内核 ec_slave_request_state）先改
 * requested_state，主站状态机在周期交换仍进行时把从站从 OP 带到 PREOP。
 * 寄存器写 AL Control 0x0120 仅作 ioctl 失败时的兜底。结构体大小须与
 * master/ioctl.h 中 ec_ioctl_slave_state_t 一致（自然对齐 4 字节）。 */
struct IghIoctlSlaveState {
    uint16_t slave_position;
    uint8_t al_state;
};
#define IGH_IOCTL_TYPE 0xa4
#define IGH_IOCTL_SLAVE_STATE _IOW(IGH_IOCTL_TYPE, 0x0b, IghIoctlSlaveState)
static_assert(sizeof(IghIoctlSlaveState) == 4,
              "IghIoctlSlaveState must match IgH 1.6.13 ec_ioctl_slave_state_t");

const char* al_state_name(unsigned al)
{
    switch (al & 0x0fu) {
    case EC_AL_STATE_INIT: return "INIT";
    case EC_AL_STATE_PREOP: return "PREOP";
    case EC_AL_STATE_SAFEOP: return "SAFEOP";
    case EC_AL_STATE_OP: return "OP";
    default: return "OTHER";
    }
}

struct ShutdownPdoView {
    bool any_axis = false;
    bool all_enable_dropped = true;
    bool all_switch_on_disabled = true;
};

struct LinearBusCtx {
    bool ok = false;
    LinearRuntime* rt = nullptr;
    const int* off_rx = nullptr;
    const int* off_tx = nullptr;
    ec_slave_config_t* sc = nullptr;
    ec_reg_request_t* al_reg = nullptr;
    uint16_t ring = 0;
};

/* 使能已掉：离开 Operation Enabled / Switched On（0x0006 到达 Ready to switch on 即可）。 */
bool cia402_enable_dropped(Cia402State st)
{
    return st != CIA402_OPERATION_ENABLED && st != CIA402_SWITCHED_ON;
}

bool cia402_at_switch_on_disabled(Cia402State st)
{
    return st == CIA402_SWITCH_ON_DISABLED || st == CIA402_NOT_READY;
}

ShutdownPdoView write_shutdown_pdos(uint8_t* pd, AxisRuntime runtime[2],
                                    const int off_rx[2][3], const int off_tx[2][7], int io_rx,
                                    LinearBusCtx* lin = nullptr)
{
    ShutdownPdoView v;
    for (int a = 0; a < 2; ++a) {
        if (!runtime[a].present) continue;
        v.any_axis = true;
        runtime[a].statusword = EC_READ_U16(pd + off_tx[a][1]);
        runtime[a].actual = EC_READ_S32(pd + off_tx[a][2]);
        const Cia402State st = cia402_state_from_statusword(runtime[a].statusword);
        if (!cia402_enable_dropped(st)) v.all_enable_dropped = false;
        if (!cia402_at_switch_on_disabled(st)) v.all_switch_on_disabled = false;
        /* 仍在 Operation Enabled / Switched On 时只发 0x0006，到 Ready to switch on；
         * 不要用 0x0006 去等 Switch-on disabled。已掉使能后再发 0x0000。 */
        const uint16_t cw = (st == CIA402_OPERATION_ENABLED || st == CIA402_SWITCHED_ON) ? 0x0006 : 0x0000;
        const int32_t tgt = runtime[a].target_frozen ? runtime[a].frozen_target : runtime[a].actual;
        EC_WRITE_U16(pd + off_rx[a][0], cw);
        EC_WRITE_S32(pd + off_rx[a][1], tgt);
        EC_WRITE_U16(pd + off_rx[a][2], 0);
    }
    if (!v.any_axis) {
        v.all_enable_dropped = true;
        v.all_switch_on_disabled = true;
    }
    if (lin && lin->ok && lin->rt && lin->rt->present && lin->off_rx && lin->off_tx && pd) {
        lin->rt->statusword = EC_READ_U16(pd + lin->off_tx[1]);
        lin->rt->actual = EC_READ_S32(pd + lin->off_tx[2]);
        const Cia402State st = cia402_state_from_statusword(lin->rt->statusword);
        v.any_axis = true;
        if (!cia402_enable_dropped(st)) v.all_enable_dropped = false;
        if (!cia402_at_switch_on_disabled(st)) v.all_switch_on_disabled = false;
        const uint16_t cw = (st == CIA402_OPERATION_ENABLED || st == CIA402_SWITCHED_ON) ? 0x0006 : 0x0000;
        EC_WRITE_U16(pd + lin->off_rx[0], cw);
        EC_WRITE_S32(pd + lin->off_rx[1], lin->rt->target_pos);
        EC_WRITE_U32(pd + lin->off_rx[2], (uint32_t)(lin->rt->profile_vel < 0 ? 0 : lin->rt->profile_vel));
        EC_WRITE_U32(pd + lin->off_rx[3], (uint32_t)(lin->rt->profile_acc < 0 ? 0 : lin->rt->profile_acc));
        EC_WRITE_U32(pd + lin->off_rx[4], (uint32_t)(lin->rt->profile_dec < 0 ? 0 : lin->rt->profile_dec));
        EC_WRITE_S32(pd + lin->off_rx[5], lin->rt->jog_vel);
        EC_WRITE_U8(pd + lin->off_rx[6], (uint8_t)lin->rt->desired_mode);
    }
    if (io_rx >= 0) EC_WRITE_U8(pd + io_rx, 0);
    return v;
}

ShutdownPdoView cyclic_shutdown_tick(ec_master_t* master, ec_domain_t* domain, uint8_t* pd,
                                     AxisRuntime runtime[2], const int off_rx[2][3], const int off_tx[2][7],
                                     int io_rx, uint32_t period, bool any_dc, timespec* wakeup,
                                     LinearBusCtx* lin = nullptr)
{
    wakeup->tv_nsec += (long)period;
    while (wakeup->tv_nsec >= 1000000000L) {
        wakeup->tv_nsec -= 1000000000L;
        wakeup->tv_sec += 1;
    }
    clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, wakeup, nullptr);
    const uint64_t now_ns = (uint64_t)wakeup->tv_sec * 1000000000ull + (uint64_t)wakeup->tv_nsec;
    ecrt_master_application_time(master, now_ns);
    ecrt_master_receive(master);
    ecrt_domain_process(domain);
    ShutdownPdoView v = write_shutdown_pdos(pd, runtime, off_rx, off_tx, io_rx, lin);
    if (any_dc) {
        ecrt_master_sync_reference_clock_to(master, now_ns);
        ecrt_master_sync_slave_clocks(master);
    }
    ecrt_domain_queue(domain);
    ecrt_master_send(master);
    return v;
}

/* 释放前经周期 PDO 降使能：0x0006 到 Ready to switch on 即视为使能已掉；再发 0x0000 尝试到 Switch-on disabled。 */
void cyclic_drop_enable(ec_master_t* master, ec_domain_t* domain, uint8_t* pd,
                        AxisRuntime runtime[2], const int off_rx[2][3], const int off_tx[2][7],
                        int io_rx, uint32_t period, bool any_dc, IghHooks& hooks,
                        LinearBusCtx* lin = nullptr)
{
    if (!master || !domain || !pd)
        return;
    log_both(hooks, LOG_INFO, "master",
             "释放前先经周期 PDO 降使能（0x0006 到 Ready to switch on，再 0x0000 到 Switch-on disabled）");
    if (period == 0) period = 1000000u;
    const uint32_t max_drop = (2000000000u / period) ? (2000000000u / period) : 2000u;
    const uint32_t max_sod = (1000000000u / period) ? (1000000000u / period) : 1000u;
    timespec wakeup{};
    clock_gettime(CLOCK_MONOTONIC, &wakeup);
    bool dropped = false;
    bool sod = false;
    uint32_t used_drop = 0;
    uint32_t used_sod = 0;
    for (uint32_t i = 0; i < max_drop; ++i) {
        ShutdownPdoView v = cyclic_shutdown_tick(master, domain, pd, runtime, off_rx, off_tx,
                                                 io_rx, period, any_dc, &wakeup, lin);
        ++used_drop;
        if (!v.any_axis || v.all_enable_dropped) {
            dropped = true;
            sod = !v.any_axis || v.all_switch_on_disabled;
            break;
        }
    }
    if (dropped && !sod) {
        for (uint32_t i = 0; i < max_sod; ++i) {
            ShutdownPdoView v = cyclic_shutdown_tick(master, domain, pd, runtime, off_rx, off_tx,
                                                     io_rx, period, any_dc, &wakeup, lin);
            ++used_sod;
            if (v.all_switch_on_disabled) {
                sod = true;
                break;
            }
        }
    }
    char buf[240];
    const double drop_s = (double)used_drop * (double)period / 1e9;
    const double sod_s = (double)used_sod * (double)period / 1e9;
    if (sod) {
        std::snprintf(buf, sizeof buf,
                      "降使能完成（Ready to switch on 用时 %.3f 秒，Switch-on disabled 用时 %.3f 秒）",
                      drop_s, sod_s);
        log_both(hooks, LOG_INFO, "master", buf);
    } else if (dropped) {
        std::snprintf(buf, sizeof buf,
                      "使能已掉（Ready to switch on 用时 %.3f 秒），未等到 Switch-on disabled（又 %.3f 秒），继续降 AL",
                      drop_s, sod_s);
        log_both(hooks, LOG_INFO, "master", buf);
    } else {
        std::snprintf(buf, sizeof buf,
                      "降使能等待超时（已 %.3f 秒），仍继续请求从站离开 OP", drop_s);
        log_both(hooks, LOG_WARN, "master", buf);
    }
}

bool ioctl_request_preop(int master_index, uint16_t ring, char* err, size_t errn)
{
    if (err && errn) err[0] = 0;
    char path[64];
    std::snprintf(path, sizeof path, "/dev/EtherCAT%d", master_index < 0 ? 0 : master_index);
    const int fd = ::open(path, O_RDWR | O_CLOEXEC);
    if (fd < 0) {
        if (err && errn)
            std::snprintf(err, errn, "打开 %s 失败 errno=%d", path, errno);
        return false;
    }
    IghIoctlSlaveState data{};
    data.slave_position = ring;
    data.al_state = (uint8_t)EC_AL_STATE_PREOP;
    const int rc = ioctl(fd, IGH_IOCTL_SLAVE_STATE, &data);
    const int saved = errno;
    ::close(fd);
    if (rc != 0) {
        if (err && errn)
            std::snprintf(err, errn, "ioctl EC_IOCTL_SLAVE_STATE pos=%u PREOP 失败 errno=%d", ring, saved);
        return false;
    }
    return true;
}

void schedule_al_control_preop(ec_reg_request_t* req)
{
    if (!req) return;
    if (ecrt_reg_request_state(req) == EC_REQUEST_BUSY) return;
    uint8_t* d = ecrt_reg_request_data(req);
    if (!d) return;
    d[0] = (uint8_t)EC_AL_STATE_PREOP;
    d[1] = 0;
    ecrt_reg_request_write(req, 0x0120, 2);
}

unsigned slave_al_state(ec_slave_config_t* sc)
{
    if (!sc) return 0;
    ec_slave_config_state_t st{};
    if (ecrt_slave_config_state(sc, &st) != 0) return 0;
    return st.al_state;
}

/* 在保持周期交换和 SYNC0/application_time 时请求 PREOP，等到配置的从站都离开 OP。
 * 成功返回 true；超时仍返回 false，调用方必须打警告后再 deactivate。 */
bool cyclic_leave_op(ec_master_t* master, ec_domain_t* domain, uint8_t* pd,
                     AxisRuntime runtime[2], const int off_rx[2][3], const int off_tx[2][7],
                     int io_rx, uint32_t period, bool any_dc,
                     ec_slave_config_t* sc[2], ec_slave_config_t* io_sc,
                     ec_reg_request_t* al_reg[2], ec_reg_request_t* io_al_reg,
                     const uint16_t axis_ring[2], uint16_t io_ring,
                     int master_index, IghHooks& hooks,
                     LinearBusCtx* lin = nullptr)
{
    if (!master || !domain || !pd)
        return true;
    if (period == 0) period = 1000000u;

    struct LeaveTarget {
        const char* name;
        ec_slave_config_t* sc;
        ec_reg_request_t* reg;
        uint16_t ring;
        bool ioctl_ok = false;
        bool used_reg = false;
    };
    LeaveTarget targets[4] = {
        {"axis0", sc ? sc[0] : nullptr, al_reg ? al_reg[0] : nullptr, axis_ring ? axis_ring[0] : (uint16_t)0, false, false},
        {"axis1", sc ? sc[1] : nullptr, al_reg ? al_reg[1] : nullptr, axis_ring ? axis_ring[1] : (uint16_t)0, false, false},
        {"io", io_sc, io_al_reg, io_ring, false, false},
        {"linear", lin && lin->ok ? lin->sc : nullptr, lin && lin->ok ? lin->al_reg : nullptr,
         lin && lin->ok ? lin->ring : (uint16_t)0, false, false},
    };

    int configured = 0;
    char line[320];
    int off = std::snprintf(line, sizeof line, "请求从站进入 PREOP（周期交换保持）");
    for (int i = 0; i < 4; ++i) {
        if (!targets[i].sc) continue;
        ++configured;
        char err[120] = {};
        targets[i].ioctl_ok = ioctl_request_preop(master_index, targets[i].ring, err, sizeof err);
        if (!targets[i].ioctl_ok) {
            targets[i].used_reg = targets[i].reg != nullptr;
            if (targets[i].used_reg) schedule_al_control_preop(targets[i].reg);
        }
        if (off < 0 || (size_t)off >= sizeof line) continue;
        const int n = targets[i].ioctl_ok
            ? std::snprintf(line + off, sizeof line - (size_t)off,
                            "；%s pos=%u ioctl=ok", targets[i].name, targets[i].ring)
            : std::snprintf(line + off, sizeof line - (size_t)off,
                            "；%s pos=%u ioctl失败%s%s，%s",
                            targets[i].name, targets[i].ring,
                            err[0] ? "：" : "", err,
                            targets[i].used_reg ? "改写 AL Control 0x0120" : "无寄存器请求可写");
        if (n < 0) off = -1;
        else off += n;
    }
    if (configured == 0) {
        log_both(hooks, LOG_INFO, "master", "没有已配置从站需要离开 OP");
        return true;
    }
    log_both(hooks, LOG_INFO, "master", line);

    const uint32_t max_cycles = (2000000000u / period) ? (2000000000u / period) : 2000u;
    timespec wakeup{};
    clock_gettime(CLOCK_MONOTONIC, &wakeup);
    bool all_left = false;
    uint32_t used = 0;
    unsigned last_al[4] = {0, 0, 0, 0};
    for (uint32_t i = 0; i < max_cycles; ++i) {
        cyclic_shutdown_tick(master, domain, pd, runtime, off_rx, off_tx,
                             io_rx, period, any_dc, &wakeup, lin);
        ++used;
        all_left = true;
        for (int t = 0; t < 4; ++t) {
            if (!targets[t].sc) continue;
            if (targets[t].used_reg && !targets[t].ioctl_ok)
                schedule_al_control_preop(targets[t].reg);
            last_al[t] = slave_al_state(targets[t].sc);
            if (last_al[t] & EC_AL_STATE_OP) all_left = false;
        }
        if (all_left) break;
    }

    char result[320];
    const double used_s = (double)used * (double)period / 1e9;
    off = std::snprintf(result, sizeof result,
                        all_left ? "离开 OP 完成（用时 %.3f 秒）" : "离开 OP 超时（已 %.3f 秒）",
                        used_s);
    for (int t = 0; t < 4; ++t) {
        if (!targets[t].sc) continue;
        last_al[t] = slave_al_state(targets[t].sc);
        if (off < 0 || (size_t)off >= sizeof result) continue;
        const int n = std::snprintf(result + off, sizeof result - (size_t)off,
                                    "；%s pos=%u al=0x%02x %s",
                                    targets[t].name, targets[t].ring, last_al[t], al_state_name(last_al[t]));
        if (n < 0) off = -1;
        else off += n;
    }
    if (!all_left && off >= 0 && (size_t)off < sizeof result) {
        const int n = std::snprintf(result + off, sizeof result - (size_t)off,
                                    "。仍有从站停留在 OP，即将 deactivate，SV660N 可能报 EE08.6");
        if (n >= 0) off += n;
        (void)off;
    }
    log_both(hooks, all_left ? LOG_INFO : LOG_WARN, "master", result);
    return all_left;
}

void log_both(IghHooks& h, LogSev sev, const char* dev, const char* text)
{
    session_log_line(sev, "igh", dev, text);
    if (h.log) h.log(h.ctx, text);
}

int release_master_logged(ec_master_t* master, bool activated, IghHooks& hooks, bool cancelled, const char* why,
                          bool al_still_op = false)
{
    if (!master) {
        if (cancelled) set_phase(hooks, IGH_PHASE_STOPPED);
        return cancelled ? 3 : 1;
    }
    char buf[200];
    std::snprintf(buf, sizeof buf, "release begin%s%s", why && why[0] ? " " : "", why ? why : "");
    log_both(hooks, LOG_INFO, "master", buf);
    if (activated) {
        if (al_still_op)
            log_both(hooks, LOG_WARN, "master",
                     "deactivate 时仍有从站停留在 OP，过程数据/SYNC0 将停止，SV660N 可能报 EE08.6");
        log_both(hooks, LOG_INFO, "master", "deactivate begin");
        ecrt_master_deactivate(master);
        log_both(hooks, LOG_INFO, "master", "deactivate end");
    }
    ecrt_release_master(master);
    log_both(hooks, LOG_INFO, "master", "release end");
    if (cancelled) set_phase(hooks, IGH_PHASE_STOPPED);
    return cancelled ? 3 : 1;
}

void prefault()
{
    char stack[1 << 18];
    std::memset(stack, 0, sizeof stack);
    static char heap[1 << 20];
    std::memset(heap, 1, sizeof heap);
}

struct SeenSlave {
    bool found = false;
    uint16_t ring = 0;
    uint32_t vendor = 0;
    uint32_t product = 0;
    uint32_t revision = 0;
    uint16_t alias = 0;
};

unsigned slave_count_of(ec_master_t* master)
{
    ec_master_info_t mi{};
    if (ecrt_master(master, &mi) != 0) return 0;
    return mi.slave_count;
}

bool locate_slave(ec_master_t* master, uint16_t alias, const std::optional<uint16_t>& position, SeenSlave& out)
{
    out = {};
    if (alias == 0) {
        if (!position) return false;
        ec_slave_info_t info;
        std::memset(&info, 0, sizeof info);
        if (ecrt_master_get_slave(master, *position, &info) < 0) return false;
        out.found = true;
        out.ring = *position;
        out.vendor = info.vendor_id;
        out.product = info.product_code;
        out.revision = info.revision_number;
        out.alias = info.alias;
        return true;
    }
    uint16_t rel = position.value_or(0);
    uint16_t seen_rel = 0;
    const unsigned nslaves = slave_count_of(master);
    for (unsigned i = 0; i < nslaves; ++i) {
        ec_slave_info_t info;
        std::memset(&info, 0, sizeof info);
        if (ecrt_master_get_slave(master, i, &info) < 0) continue;
        if (info.alias != alias) continue;
        if (seen_rel == rel) {
            out.found = true;
            out.ring = i;
            out.vendor = info.vendor_id;
            out.product = info.product_code;
            out.revision = info.revision_number;
            out.alias = info.alias;
            return true;
        }
        ++seen_rel;
    }
    return false;
}

uint16_t config_position(const std::optional<uint16_t>& position)
{
    return position.value_or(0);
}

bool identity_ok(const SeenSlave& seen, uint32_t vendor, uint32_t product, uint32_t revision)
{
    return seen.vendor == vendor && seen.product == product && seen.revision == revision;
}

bool config_servo(ec_master_t* master, ec_domain_t* domain, const AxisJson& ax,
                  ec_slave_config_t** sc_out, int off_rx[3], int off_tx[7],
                  char* err, int err_n)
{
    *sc_out = ecrt_master_slave_config(master, *ax.alias, config_position(ax.position),
                                       ax.vendor.value(), ax.product.value());
    if (!*sc_out) {
        std::snprintf(err, err_n, "轴 alias %u 无法配置（vendor/product 或主站拒绝）", *ax.alias);
        return false;
    }
    /* 出厂上电分配仍是 0x1701/0x1B01。这里在 PREOP 把 SM2/SM3 改到
     * 可变组 0x1600/0x1A00，并按 ESI/对象字典默认值写入这两张可写映射。
     * 不要改写 0x1701/0x1B01。SM0–3 方向和 SM2 看门狗与原先一致。 */
    int nrx = 0, ntx = 0;
    const PdoEntry* rx = servo_rpdo(&nrx);
    const PdoEntry* tx = servo_tpdo(&ntx);
    if (nrx <= 0 || nrx > 3 || ntx <= 0 || ntx > 7
        || pdo_bytes(rx, nrx) != SERVO_RPDO_BYTES
        || pdo_bytes(tx, ntx) != SERVO_TPDO_BYTES) {
        std::snprintf(err, err_n, "轴 alias %u 可变 PDO 0x1600/0x1A00 表大小无效", *ax.alias);
        return false;
    }
    ec_pdo_entry_info_t rx_e[3], tx_e[7];
    for (int i = 0; i < nrx; ++i) {
        rx_e[i].index = rx[i].index;
        rx_e[i].subindex = rx[i].subindex;
        rx_e[i].bit_length = rx[i].bitlen;
    }
    for (int i = 0; i < ntx; ++i) {
        tx_e[i].index = tx[i].index;
        tx_e[i].subindex = tx[i].subindex;
        tx_e[i].bit_length = tx[i].bitlen;
    }
    ec_pdo_info_t pdos[2] = {
        {SERVO_RPDO_INDEX, (unsigned)nrx, rx_e},
        {SERVO_TPDO_INDEX, (unsigned)ntx, tx_e},
    };
    ec_sync_info_t syncs[] = {
        {0, EC_DIR_OUTPUT, 0, nullptr, EC_WD_DISABLE},
        {1, EC_DIR_INPUT, 0, nullptr, EC_WD_DISABLE},
        {2, EC_DIR_OUTPUT, 1, &pdos[0], EC_WD_ENABLE},
        {3, EC_DIR_INPUT, 1, &pdos[1], EC_WD_DISABLE},
        {0xff, EC_DIR_INVALID, 0, nullptr, EC_WD_DEFAULT},
    };
    if (ecrt_slave_config_pdos(*sc_out, EC_END, syncs)) {
        std::snprintf(err, err_n, "轴 alias %u PDO 配置失败（ESI 可变组 0x1600/0x1A00）", *ax.alias);
        return false;
    }
    if (ax.dc) {
        if (ecrt_slave_config_dc(*sc_out, ax.dc->assign_activate, ax.dc->sync0_cycle_ns,
                                 ax.dc->sync0_shift_ns, 0, 0)) {
            std::snprintf(err, err_n,
                          "轴 alias %u DC 配置失败 assignActivate=0x%04x cycle=%u shift=%d",
                          *ax.alias, ax.dc->assign_activate, ax.dc->sync0_cycle_ns, ax.dc->sync0_shift_ns);
            return false;
        }
    }
    /* CSP 模式作为激活前的配置 SDO，避免激活后阻塞 download 卡住周期线程。 */
    if (ecrt_slave_config_sdo8(*sc_out, 0x6060, 0, 8)) {
        std::snprintf(err, err_n, "轴 alias %u 排队写入 0x6060=8 失败", *ax.alias);
        return false;
    }
    const uint16_t rx_idx[3] = {0x6040, 0x607A, 0x60B8};
    const uint16_t tx_idx[7] = {0x603F, 0x6041, 0x6064, 0x60BC, 0x60B9, 0x60BA, 0x60FD};
    for (int i = 0; i < 3; ++i) {
        unsigned bit = 0;
        off_rx[i] = ecrt_slave_config_reg_pdo_entry(*sc_out, rx_idx[i], 0, domain, &bit);
        if (off_rx[i] < 0) {
            std::snprintf(err, err_n, "轴 alias %u RPDO 0x%04x 登记失败 rc=%d（可变组 0x1600 中未找到该条目）", *ax.alias, rx_idx[i], off_rx[i]);
            return false;
        }
    }
    for (int i = 0; i < 7; ++i) {
        unsigned bit = 0;
        off_tx[i] = ecrt_slave_config_reg_pdo_entry(*sc_out, tx_idx[i], 0, domain, &bit);
        if (off_tx[i] < 0) {
            std::snprintf(err, err_n, "轴 alias %u TPDO 0x%04x 登记失败 rc=%d（可变组 0x1A00 中未找到该条目）",
                          *ax.alias, tx_idx[i], off_tx[i]);
            return false;
        }
    }
    if (off_rx[1] != off_rx[0] + OFF_607A || off_rx[2] != off_rx[0] + OFF_60B8) {
        std::snprintf(err, err_n, "轴 alias %u RPDO 偏移不是 0x1600 布局（6040=%d 607A=%d 60B8=%d）",
                      *ax.alias, off_rx[0], off_rx[1], off_rx[2]);
        return false;
    }
    /* off_tx[] 下标含义不变：[0]=603F [1]=6041 [2]=6064 [3]=60BC [4]=60B9 [5]=60BA [6]=60FD。
     * 0x1A00 中 0x603F 在字节 16，不能再把 off_tx[0] 当作组起始。 */
    const int tx_base = off_tx[0] - OFF_603F;
    if (tx_base < 0
        || off_tx[1] != tx_base + OFF_6041
        || off_tx[2] != tx_base + OFF_6064
        || off_tx[3] != tx_base + OFF_60BC
        || off_tx[4] != tx_base + OFF_60B9
        || off_tx[5] != tx_base + OFF_60BA
        || off_tx[6] != tx_base + OFF_60FD) {
        std::snprintf(err, err_n,
                      "轴 alias %u TPDO 偏移不是 0x1A00 ESI/OD 布局（603F=%d 6041=%d 6064=%d 60BC=%d 60B9=%d 60BA=%d 60FD=%d）",
                      *ax.alias, off_tx[0], off_tx[1], off_tx[2], off_tx[3], off_tx[4], off_tx[5], off_tx[6]);
        return false;
    }
    return true;
}

bool config_linear(ec_master_t* master, ec_domain_t* domain, const LinearAxisJson& ax,
                   ec_slave_config_t** sc_out, int off_rx[7], int off_tx[5],
                   char* err, int err_n)
{
    *sc_out = ecrt_master_slave_config(master, *ax.alias, config_position(ax.position),
                                       ax.vendor.value(), ax.product.value());
    if (!*sc_out) {
        std::snprintf(err, err_n, "直线步进 alias %u 无法配置（vendor/product 或主站拒绝）", *ax.alias);
        return false;
    }
    int nrx = 0, ntx = 0;
    const PdoEntry* rx = linear_rpdo(&nrx);
    const PdoEntry* tx = linear_tpdo(&ntx);
    ec_pdo_entry_info_t rx_e[7], tx_e[5];
    for (int i = 0; i < nrx; ++i) {
        rx_e[i].index = rx[i].index;
        rx_e[i].subindex = rx[i].subindex;
        rx_e[i].bit_length = rx[i].bitlen;
    }
    for (int i = 0; i < ntx; ++i) {
        tx_e[i].index = tx[i].index;
        tx_e[i].subindex = tx[i].subindex;
        tx_e[i].bit_length = tx[i].bitlen;
    }
    ec_pdo_info_t pdos[2] = {
        {LINEAR_RPDO_INDEX, (unsigned)nrx, rx_e},
        {LINEAR_TPDO_INDEX, (unsigned)ntx, tx_e},
    };
    ec_sync_info_t syncs[] = {
        {0, EC_DIR_OUTPUT, 0, nullptr, EC_WD_DISABLE},
        {1, EC_DIR_INPUT, 0, nullptr, EC_WD_DISABLE},
        {2, EC_DIR_OUTPUT, 1, &pdos[0], EC_WD_ENABLE},
        {3, EC_DIR_INPUT, 1, &pdos[1], EC_WD_DISABLE},
        {0xff, EC_DIR_INVALID, 0, nullptr, EC_WD_DEFAULT},
    };
    if (ecrt_slave_config_pdos(*sc_out, EC_END, syncs)) {
        std::snprintf(err, err_n, "直线步进 alias %u 合并 PDO 0x1600/0x1A00 重映射被拒绝", *ax.alias);
        return false;
    }
    if (ax.dc) {
        if (ecrt_slave_config_dc(*sc_out, ax.dc->assign_activate, ax.dc->sync0_cycle_ns,
                                 ax.dc->sync0_shift_ns, 0, 0)) {
            std::snprintf(err, err_n,
                          "直线步进 alias %u DC 配置失败 assignActivate=0x%04x cycle=%u shift=%d",
                          *ax.alias, ax.dc->assign_activate, ax.dc->sync0_cycle_ns, ax.dc->sync0_shift_ns);
            return false;
        }
    }
    /* 出厂默认 CSP=8，必须改成 PP=1。禁止写 8。 */
    if (ecrt_slave_config_sdo8(*sc_out, 0x6060, 0, 1)) {
        std::snprintf(err, err_n, "直线步进 alias %u 排队写入 0x6060=1（PP）失败", *ax.alias);
        return false;
    }
    if (!ax.peak_current_01a) {
        std::snprintf(err, err_n, "直线步进 alias %u 未配置峰值电流，拒绝登记（0x2000）", *ax.alias);
        return false;
    }
    /* 0x2000 为 DINT/UDINT，单位 0.1 A。1.2 A 写入 12。 */
    if (ecrt_slave_config_sdo32(*sc_out, 0x2000, 0, (uint32_t)(int32_t)*ax.peak_current_01a)) {
        std::snprintf(err, err_n, "直线步进 alias %u 排队写入 0x2000=%d（0.1A 单位）失败",
                      *ax.alias, *ax.peak_current_01a);
        return false;
    }
    const uint16_t rx_idx[7] = {0x6040, 0x607A, 0x6081, 0x6083, 0x6084, 0x60FF, 0x6060};
    const uint8_t rx_sub[7] = {0, 0, 0, 0, 0, 0, 0};
    for (int i = 0; i < 7; ++i) {
        unsigned bit = 0;
        off_rx[i] = ecrt_slave_config_reg_pdo_entry(*sc_out, rx_idx[i], rx_sub[i], domain, &bit);
        if (off_rx[i] < 0) {
            std::snprintf(err, err_n, "直线步进 alias %u RPDO 0x%04x 登记失败 rc=%d",
                          *ax.alias, rx_idx[i], off_rx[i]);
            return false;
        }
    }
    const uint16_t tx_idx[5] = {0x603F, 0x6041, 0x6064, 0x60FD, 0x6061};
    for (int i = 0; i < 5; ++i) {
        unsigned bit = 0;
        off_tx[i] = ecrt_slave_config_reg_pdo_entry(*sc_out, tx_idx[i], 0, domain, &bit);
        if (off_tx[i] < 0) {
            std::snprintf(err, err_n, "直线步进 alias %u TPDO 0x%04x 登记失败 rc=%d",
                          *ax.alias, tx_idx[i], off_tx[i]);
            return false;
        }
    }
    const int exp_rx[7] = {LIN_OFF_6040, LIN_OFF_607A, LIN_OFF_6081, LIN_OFF_6083, LIN_OFF_6084, LIN_OFF_60FF, LIN_OFF_6060};
    const int exp_tx[5] = {LIN_OFF_603F, LIN_OFF_6041, LIN_OFF_6064, LIN_OFF_60FD, LIN_OFF_6061};
    for (int i = 0; i < 7; ++i) {
        if (off_rx[i] != off_rx[0] + exp_rx[i]) {
            std::snprintf(err, err_n,
                          "直线步进 alias %u RPDO 偏移不是合并 23 字节布局（6040=%d 607A=%d 6081=%d 6083=%d 6084=%d 60FF=%d 6060=%d）",
                          *ax.alias, off_rx[0], off_rx[1], off_rx[2], off_rx[3], off_rx[4], off_rx[5], off_rx[6]);
            return false;
        }
    }
    for (int i = 0; i < 5; ++i) {
        if (off_tx[i] != off_tx[0] + exp_tx[i]) {
            std::snprintf(err, err_n,
                          "直线步进 alias %u TPDO 偏移不是合并 13 字节布局（603F=%d 6041=%d 6064=%d 60FD=%d 6061=%d）",
                          *ax.alias, off_tx[0], off_tx[1], off_tx[2], off_tx[3], off_tx[4]);
            return false;
        }
    }
    (void)exp_rx;
    return true;
}

} // namespace

int igh_session_attempt(const AppJson& cfg, IghHooks hooks, int attempt)
{
    char err[240];
    set_phase(hooks, IGH_PHASE_START);
    ec_master_t* master = ecrt_request_master((unsigned)cfg.master_index);
    if (!master) {
        std::snprintf(err, sizeof err, "无法申请 IgH 主站 index=%d（可能已被其他进程占用）", cfg.master_index);
        log_both(hooks, LOG_ERROR, "master", err);
        fail_reason(hooks, err);
        set_phase(hooks, IGH_PHASE_FAILED);
        return 1;
    }
    std::snprintf(err, sizeof err, "已申请主站，开始定位从站（attempt=%d epoch=%u）", attempt, hooks.epoch);
    log_both(hooks, LOG_INFO, "master", err);
    if (hook_cancelled(hooks)) {
        return release_master_logged(master, false, hooks, true, "取消于 request_master 之后");
    }
    const unsigned nslaves = slave_count_of(master);
    for (unsigned si = 0; si < nslaves; ++si) {
        ec_slave_info_t info{};
        if (ecrt_master_get_slave(master, si, &info) != 0) continue;
        std::snprintf(err, sizeof err,
                      "总线从站 pos=%u alias=%u al=0x%02x err_flag=%u vendor=0x%x product=0x%x",
                      si, info.alias, info.al_state, info.error_flag, info.vendor_id, info.product_code);
        log_both(hooks, info.error_flag ? LOG_WARN : LOG_INFO, "master", err);
    }

    ec_slave_config_t* sc[2] = {nullptr, nullptr};
    ec_sdo_request_t* mode_req[2] = {nullptr, nullptr};
    ec_sdo_request_t* qs_req[2] = {nullptr, nullptr};
    ec_reg_request_t* al_reg[2] = {nullptr, nullptr};
    ec_reg_request_t* io_al_reg = nullptr;
    ec_slave_config_t* lin_sc = nullptr;
    ec_sdo_request_t* lin_qs_req = nullptr;
    ec_reg_request_t* lin_al_reg = nullptr;
    int lin_off_rx[7] = {};
    int lin_off_tx[5] = {};
    bool lin_ok = false;
    uint16_t lin_ring = 0;
    SeenSlave lin_seen{};
    uint16_t al_code[4] = {0, 0, 0, 0};
    bool al_reg_sent[4] = {false, false, false, false};
    int off_rx[2][3] = {};
    int off_tx[2][7] = {};
    bool axis_ok[2] = {false, false};
    uint16_t axis_ring[2] = {0, 0};
    bool any_dc = false;
    int enabled_ecat = 0;

    for (int i = 0; i < cfg.axes.size() && i < 2; ++i) {
        if (!cfg.axes[i].enabled) continue;
        ++enabled_ecat;
        SeenSlave seen;
        if (!cfg.axes[i].alias || (*cfg.axes[i].alias == 0 && !cfg.axes[i].position) ||
            !locate_slave(master, *cfg.axes[i].alias, cfg.axes[i].position, seen)) {
            std::snprintf(err, sizeof err, "轴[%d] alias %u 不在线上，本会话不登记", i, cfg.axes[i].alias.value_or(0));
            log_both(hooks, LOG_ERROR, "axis", err);
            continue;
        }
        std::snprintf(err, sizeof err,
                      "轴[%d] 定位 ring=%u alias_eff=%u vendor=0x%x product=0x%x rev=0x%x",
                      i, seen.ring, seen.alias, seen.vendor, seen.product, seen.revision);
        log_both(hooks, LOG_INFO, "axis", err);
        if (!cfg.axes[i].vendor || !cfg.axes[i].product || !cfg.axes[i].revision ||
            !identity_ok(seen, *cfg.axes[i].vendor, *cfg.axes[i].product, *cfg.axes[i].revision)) {
            std::snprintf(err, sizeof err,
                          "轴[%d] alias %u 身份与配置不一致（配置 0x%x/0x%x/0x%x），不登记",
                          i, *cfg.axes[i].alias,
                          cfg.axes[i].vendor.value_or(0), cfg.axes[i].product.value_or(0),
                          cfg.axes[i].revision.value_or(0));
            log_both(hooks, LOG_ERROR, "axis", err);
            continue;
        }
    }

    const bool want_linear = cfg.has_linear && cfg.linear.enabled;
    bool lin_identity_ok = false;
    if (want_linear) {
        ++enabled_ecat;
        const LinearAxisJson& L = cfg.linear;
        if (!L.alias || !L.vendor || !L.product || !L.revision ||
            (*L.alias == 0 && !L.position) ||
            !locate_slave(master, *L.alias, L.position, lin_seen)) {
            std::snprintf(err, sizeof err,
                          "直线步进 alias %u 未在总线上，本会话失败（该从站已启用，未登记会导致过程数据域工作计数不完整）",
                          L.alias.value_or(0));
            log_both(hooks, LOG_ERROR, "linear", err);
            ecrt_release_master(master);
            fail_reason(hooks, err);
            set_phase(hooks, IGH_PHASE_FAILED);
            return 1;
        }
        std::snprintf(err, sizeof err,
                      "直线步进 定位 ring=%u alias_eff=%u vendor=0x%x product=0x%x rev=0x%x",
                      lin_seen.ring, lin_seen.alias, lin_seen.vendor, lin_seen.product, lin_seen.revision);
        log_both(hooks, LOG_INFO, "linear", err);
        if (!identity_ok(lin_seen, *L.vendor, *L.product, *L.revision)) {
            std::snprintf(err, sizeof err,
                          "直线步进 alias %u 身份与配置不一致（配置 0x%x/0x%x/0x%x，线上 0x%x/0x%x/0x%x）",
                          *L.alias, *L.vendor, *L.product, *L.revision,
                          lin_seen.vendor, lin_seen.product, lin_seen.revision);
            log_both(hooks, LOG_ERROR, "linear", err);
            ecrt_release_master(master);
            fail_reason(hooks, err);
            set_phase(hooks, IGH_PHASE_FAILED);
            return 1;
        }
        if (!L.peak_current_01a) {
            std::snprintf(err, sizeof err, "直线步进 alias %u 未配置峰值电流（0x2000），拒绝连接", *L.alias);
            log_both(hooks, LOG_ERROR, "linear", err);
            ecrt_release_master(master);
            fail_reason(hooks, err);
            set_phase(hooks, IGH_PHASE_FAILED);
            return 1;
        }
        lin_identity_ok = true;
        /* 0x6092-01 与 pulsesPerRev：只核对，不在此改写（改完需重启驱动器才生效）。 */
        uint8_t raw[4] = {};
        size_t got = 0;
        uint32_t abort = 0;
        int rc = ecrt_master_sdo_upload(master, lin_seen.ring, 0x6092, 1, raw, sizeof raw, &got, &abort);
        uint32_t feed = (uint32_t)raw[0] | ((uint32_t)raw[1] << 8) | ((uint32_t)raw[2] << 16) | ((uint32_t)raw[3] << 24);
        if (rc != 0) {
            std::snprintf(err, sizeof err, "直线步进 0x6092-01 回读失败 rc=%d abort=0x%x，继续（默认期望 %u P/转）",
                          rc, abort, L.pulses_per_rev);
            log_both(hooks, LOG_WARN, "linear", err);
        } else if (feed != L.pulses_per_rev) {
            std::snprintf(err, sizeof err,
                          "直线步进 0x6092-01=%u，配置 pulsesPerRev=%u；改细分需重启驱动器后才生效，本会话不改写",
                          feed, L.pulses_per_rev);
            log_both(hooks, LOG_WARN, "linear", err);
        } else {
            std::snprintf(err, sizeof err, "直线步进 0x6092-01=%u P/转，与配置一致", feed);
            log_both(hooks, LOG_INFO, "linear", err);
        }
    }

        bool want_io = cfg.io.enabled && cfg.io.alias && cfg.io.vendor && cfg.io.product && cfg.io.revision
        && cfg.io.module_ident && (*cfg.io.alias != 0 || cfg.io.position.has_value());
    SeenSlave io_seen;
    bool io_identity_ok = false;
    if (cfg.io.enabled) {
        ++enabled_ecat;
        if (!want_io || !locate_slave(master, *cfg.io.alias, cfg.io.position, io_seen) ||
            !identity_ok(io_seen, *cfg.io.vendor, *cfg.io.product, *cfg.io.revision)) {
            log_both(hooks, LOG_ERROR, "io", "IO 不在线上或身份不一致，本会话不登记");
        } else if (*cfg.io.alias == 0 && io_seen.ring != *cfg.io.position) {
            log_both(hooks, LOG_ERROR, "io", "IO 绝对位置与配置不一致，本会话不登记");
        } else {
            std::snprintf(err, sizeof err, "IO 定位 ring=%u alias_eff=%u vendor=0x%x product=0x%x rev=0x%x",
                          io_seen.ring, io_seen.alias, io_seen.vendor, io_seen.product, io_seen.revision);
            log_both(hooks, LOG_INFO, "io", err);
            uint8_t raw[4] = {};
            size_t got = 0;
            uint32_t abort = 0;
            uint8_t sub = (uint8_t)(cfg.io.slot + 1);
            int rc = ecrt_master_sdo_upload(master, io_seen.ring, 0xF030, sub, raw, sizeof raw, &got, &abort);
            uint32_t ident = (uint32_t)raw[0] | ((uint32_t)raw[1] << 8) | ((uint32_t)raw[2] << 16) | ((uint32_t)raw[3] << 24);
            if (rc != 0 || got < 4 || ident != *cfg.io.module_ident) {
                std::snprintf(err, sizeof err,
                              "IO 0xF030:%02X 模块身份未确认 rc=%d errno=%d abort=0x%x got=%zu ident=0x%x 期望=0x%x，不登记",
                              sub, rc, errno, abort, got, ident, *cfg.io.module_ident);
                log_both(hooks, LOG_ERROR, "io", err);
            } else {
                io_identity_ok = true;
                log_both(hooks, LOG_INFO, "io", "0xF030 模块身份已确认");
            }
        }
    }

    ec_domain_t* domain = ecrt_master_create_domain(master);
    if (!domain) {
        ecrt_release_master(master);
        log_both(hooks, LOG_ERROR, "master", "无法创建过程数据域");
        fail_reason(hooks, "无法创建过程数据域");
        set_phase(hooks, IGH_PHASE_FAILED);
        return 1;
    }

    for (int i = 0; i < cfg.axes.size() && i < 2; ++i) {
        if (!cfg.axes[i].enabled || !cfg.axes[i].alias) continue;
        SeenSlave seen;
        if ((*cfg.axes[i].alias == 0 && !cfg.axes[i].position) ||
            !locate_slave(master, *cfg.axes[i].alias, cfg.axes[i].position, seen)) continue;
        if (!cfg.axes[i].vendor || !cfg.axes[i].product || !cfg.axes[i].revision) continue;
        if (!identity_ok(seen, *cfg.axes[i].vendor, *cfg.axes[i].product, *cfg.axes[i].revision))
            continue;
        if (!config_servo(master, domain, cfg.axes[i], &sc[i], off_rx[i], off_tx[i], err, sizeof err)) {
            log_both(hooks, LOG_ERROR, "axis", err);
            ecrt_release_master(master);
            fail_reason(hooks, err);
            set_phase(hooks, IGH_PHASE_FAILED);
            return 1;
        }
        axis_ok[i] = true;
        axis_ring[i] = seen.ring;
        if (cfg.axes[i].dc) {
            any_dc = true;
            std::snprintf(err, sizeof err,
                          "轴[%d] DC assignActivate=0x%04x sync0=%u ns shift=%d（1 ms 为验证目标，不是已证性能）",
                          i, cfg.axes[i].dc->assign_activate, cfg.axes[i].dc->sync0_cycle_ns,
                          cfg.axes[i].dc->sync0_shift_ns);
            log_both(hooks, LOG_INFO, "axis", err);
        } else {
            log_both(hooks, LOG_WARN, "axis", "未配置 DC，连接可读数但不会开放运行使能");
        }
        std::snprintf(err, sizeof err,
                      "轴[%d] PDO 0x1600/0x1A00 偏移 RPDO 6040=%d 607A=%d 60B8=%d  TPDO 603F=%d 6041=%d 6064=%d 60BC=%d 60B9=%d 60BA=%d 60FD=%d",
                      i, off_rx[i][0], off_rx[i][1], off_rx[i][2],
                      off_tx[i][0], off_tx[i][1], off_tx[i][2], off_tx[i][3],
                      off_tx[i][4], off_tx[i][5], off_tx[i][6]);
        log_both(hooks, LOG_INFO, "axis", err);
        mode_req[i] = ecrt_slave_config_create_sdo_request(sc[i], 0x6061, 0, 1);
        if (mode_req[i]) ecrt_sdo_request_timeout(mode_req[i], 2000);
        else log_both(hooks, LOG_WARN, "axis", "无法创建 0x6061 回读请求，将不能确认 CSP");
        qs_req[i] = ecrt_slave_config_create_sdo_request(sc[i], 0x6040, 0, 2);
        if (qs_req[i]) ecrt_sdo_request_timeout(qs_req[i], 200);
        else log_both(hooks, LOG_WARN, "axis", "无法创建 0x6040 快停 SDO 请求，将仅走 PDO 快停");
        al_reg[i] = ecrt_slave_config_create_reg_request(sc[i], 2);
    }

    ec_slave_config_t* io_sc = nullptr;
    int io_rx = -1, io_val0 = -1, io_vma0 = -1;
    if (io_identity_ok) {
        io_sc = ecrt_master_slave_config(master, *cfg.io.alias, config_position(cfg.io.position),
                                         cfg.io.vendor.value(), cfg.io.product.value());
        if (!io_sc) {
            log_both(hooks, LOG_ERROR, "io", "IO 别名无法配置");
            ecrt_release_master(master);
            fail_reason(hooks, "IO 别名无法配置");
            set_phase(hooks, IGH_PHASE_FAILED);
            return 1;
        }
        ec_pdo_entry_info_t rx_e[2] = {{0x7000, 1, 1}, {0x0000, 0, 15}};
        ec_pdo_entry_info_t tx_e[16];
        for (int c = 0; c < 8; ++c) {
            tx_e[c].index = 0x6000;
            tx_e[c].subindex = ae_val_subindex(c);
            tx_e[c].bit_length = 16;
        }
        for (int c = 0; c < 8; ++c) {
            tx_e[8 + c].index = 0x6000;
            tx_e[8 + c].subindex = ae_vma_subindex(c);
            tx_e[8 + c].bit_length = 32;
        }
        ec_pdo_info_t pdos[2] = {{0x1600, 2, rx_e}, {0x1A00, 16, tx_e}};
        ec_sync_info_t syncs[] = {
            {0, EC_DIR_OUTPUT, 0, nullptr, EC_WD_DISABLE},
            {1, EC_DIR_INPUT, 0, nullptr, EC_WD_DISABLE},
            {2, EC_DIR_OUTPUT, 1, &pdos[0], EC_WD_ENABLE},
            {3, EC_DIR_INPUT, 1, &pdos[1], EC_WD_DISABLE},
            {0xff, EC_DIR_INVALID, 0, nullptr, EC_WD_DEFAULT},
        };
        if (ecrt_slave_config_pdos(io_sc, EC_END, syncs)) {
            log_both(hooks, LOG_ERROR, "io", "IO PDO 配置失败（ESI 0x1600/0x1A00）");
            ecrt_release_master(master);
            fail_reason(hooks, "IO PDO 配置失败");
            set_phase(hooks, IGH_PHASE_FAILED);
            return 1;
        }
        unsigned bit = 0;
        io_rx = ecrt_slave_config_reg_pdo_entry(io_sc, 0x7000, 1, domain, &bit);
        io_val0 = ecrt_slave_config_reg_pdo_entry(io_sc, 0x6000, 0x01, domain, &bit);
        io_vma0 = ecrt_slave_config_reg_pdo_entry(io_sc, 0x6000, 0x09, domain, &bit);
        if (io_val0 < 0 || io_vma0 < 0 || io_vma0 != io_val0 + 16) {
            std::snprintf(err, sizeof err, "IO 通道偏移与 ESI 48 字节布局不一致 val0=%d vma0=%d rx=%d",
                          io_val0, io_vma0, io_rx);
            log_both(hooks, LOG_ERROR, "io", err);
            ecrt_release_master(master);
            fail_reason(hooks, err);
            set_phase(hooks, IGH_PHASE_FAILED);
            return 1;
        }
        std::snprintf(err, sizeof err, "IO PDO 登记 val0=%d vma0=%d rx=%d（力传读 0x6000:09/0x0A VmACh REAL32，偏移 vma0+ch*4；10 mA=0 N，20 mA=4900 N）", io_val0, io_vma0, io_rx);
        log_both(hooks, LOG_INFO, "io", err);
        io_al_reg = ecrt_slave_config_create_reg_request(io_sc, 2);
    }

    if (want_linear && lin_identity_ok) {
        if (!config_linear(master, domain, cfg.linear, &lin_sc, lin_off_rx, lin_off_tx, err, sizeof err)) {
            log_both(hooks, LOG_ERROR, "linear", err);
            ecrt_release_master(master);
            fail_reason(hooks, err);
            set_phase(hooks, IGH_PHASE_FAILED);
            return 1;
        }
        lin_ok = true;
        lin_ring = lin_seen.ring;
        if (cfg.linear.dc && cfg.linear.dc->assign_activate != 0) {
            any_dc = true;
            std::snprintf(err, sizeof err,
                          "直线步进 DC assignActivate=0x%04x sync0=%u ns shift=%d",
                          cfg.linear.dc->assign_activate, cfg.linear.dc->sync0_cycle_ns,
                          cfg.linear.dc->sync0_shift_ns);
            log_both(hooks, LOG_INFO, "linear", err);
        } else {
            log_both(hooks, LOG_INFO, "linear",
                     "直线步进按 PP/PV 使用 FreeRun，不配置 SYNC0（手册 6.8.1：FreeRun 适用于协议位置等非同步模式；ESI AssignActivate=0x0000）。避免再叠加约 5 秒 DC 锁定等待");
        }
        std::snprintf(err, sizeof err,
                      "直线步进 合并 PDO 0x1600/0x1A00 偏移 RPDO 6040=%d 607A=%d 6081=%d 6083=%d 6084=%d 60FF=%d 6060=%d  TPDO 603F=%d 6041=%d 6064=%d 60FD=%d 6061=%d  0x2000=%d (0.1A；1.2A 按峰值写 12)",
                      lin_off_rx[0], lin_off_rx[1], lin_off_rx[2], lin_off_rx[3], lin_off_rx[4], lin_off_rx[5], lin_off_rx[6],
                      lin_off_tx[0], lin_off_tx[1], lin_off_tx[2], lin_off_tx[3], lin_off_tx[4],
                      cfg.linear.peak_current_01a.value_or(0));
        log_both(hooks, LOG_INFO, "linear", err);
        lin_qs_req = ecrt_slave_config_create_sdo_request(lin_sc, 0x6040, 0, 2);
        if (lin_qs_req) ecrt_sdo_request_timeout(lin_qs_req, 200);
        else log_both(hooks, LOG_WARN, "linear", "无法创建 0x6040 快停 SDO 请求，将仅走 PDO 快停");
        lin_al_reg = ecrt_slave_config_create_reg_request(lin_sc, 2);
    } else if (want_linear) {
        const char* msg = "直线步进已启用但身份未确认，本会话失败";
        log_both(hooks, LOG_ERROR, "linear", msg);
        ecrt_release_master(master);
        fail_reason(hooks, msg);
        set_phase(hooks, IGH_PHASE_FAILED);
        return 1;
    }

    bool any_registered = axis_ok[0] || axis_ok[1] || io_sc != nullptr || lin_ok;
    if (!any_registered) {
        const char* msg = enabled_ecat ? "启用的 EtherCAT 从站都没有登记进域" : "没有启用的 EtherCAT 从站";
        log_both(hooks, LOG_ERROR, "master", msg);
        ecrt_release_master(master);
        fail_reason(hooks, msg);
        set_phase(hooks, IGH_PHASE_FAILED);
        return 1;
    }

    prefault();
    bool realtime_ok = true;
    if (cfg.rt.mlock) {
        if (mlockall(MCL_CURRENT | MCL_FUTURE) != 0) {
            realtime_ok = false;
            std::snprintf(err, sizeof err, "mlockall 失败 errno=%d，按诊断模式继续", errno);
            log_both(hooks, LOG_WARN, "rt", err);
        } else {
            log_both(hooks, LOG_INFO, "rt", "mlockall 成功");
        }
    }

    if (hook_cancelled(hooks)) {
        return release_master_logged(master, false, hooks, true, "取消于 activate 之前");
    }
    bool activated = false;
    /* DC / 进 OP 需要 application_time 在 activate 之时或之前就开始发送。 */
    send_application_time(master);
    for (int k = 0; k < 3; ++k) {
        timespec sl{};
        sl.tv_nsec = 1000000L;
        nanosleep(&sl, nullptr);
        send_application_time(master);
    }
    log_both(hooks, LOG_INFO, "master", "application_time 已在 activate 之前发送");
    log_both(hooks, LOG_INFO, "master", "activate begin");
    if (ecrt_master_activate(master)) {
        log_both(hooks, LOG_ERROR, "master", "主站激活失败");
        fail_reason(hooks, "主站激活失败");
        return release_master_logged(master, false, hooks, hook_cancelled(hooks), "activate 失败");
    }
    activated = true;
    log_both(hooks, LOG_INFO, "master", "activate end");
    if (hook_cancelled(hooks)) {
        return release_master_logged(master, true, hooks, true, "取消于 activate 之后");
    }
    uint8_t* pd = ecrt_domain_data(domain);
    if (!pd) {
        log_both(hooks, LOG_ERROR, "master", "激活后过程数据指针为空");
        ecrt_master_deactivate(master);
        ecrt_release_master(master);
        fail_reason(hooks, "过程数据指针为空");
        set_phase(hooks, IGH_PHASE_FAILED);
        return 1;
    }
    log_both(hooks, LOG_INFO, "master", "主站已激活，进入周期交换（不在此处阻塞 SDO）");

    bool fifo = false;
    if (realtime_ok) {
        sched_param sp{};
        sp.sched_priority = cfg.rt.fifo_priority;
        if (sched_setscheduler(0, SCHED_FIFO, &sp) != 0) {
            realtime_ok = false;
            std::snprintf(err, sizeof err, "SCHED_FIFO 失败 errno=%d，诊断模式继续，不开放运行使能", errno);
            log_both(hooks, LOG_WARN, "rt", err);
        } else {
            fifo = true;
            log_both(hooks, LOG_INFO, "rt", "SCHED_FIFO 已设置");
        }
        if (cfg.rt.cpu_affinity) {
            cpu_set_t set;
            CPU_ZERO(&set);
            CPU_SET(*cfg.rt.cpu_affinity, &set);
            if (sched_setaffinity(0, sizeof set, &set) != 0) {
                realtime_ok = false;
                std::snprintf(err, sizeof err, "cpu affinity 失败 errno=%d", errno);
                log_both(hooks, LOG_WARN, "rt", err);
            }
        }
    }
    if (!realtime_ok) log_both(hooks, LOG_WARN, "rt", "实时权限不足：只做数据交换，不开放运行使能");

    AxisRuntime runtime[2];
    VirtualMaster vm;
    for (int i = 0; i < 2; ++i) {
        runtime[i].enabled = i < cfg.axes.size() && cfg.axes[i].enabled;
        runtime[i].present = axis_ok[i];
        runtime[i].mode_confirmed = false;
        runtime[i].dc_ready = i < cfg.axes.size() && cfg.axes[i].dc.has_value();
        bool allow_cfg = i < cfg.axes.size() && cfg.axes[i].allow_motion;
        runtime[i].allow_motion = allow_cfg && realtime_ok && runtime[i].dc_ready;
        runtime[i].operation_requested = false;
        cia402_init(&runtime[i].fsm);
        if (i < cfg.axes.size()) {
            runtime[i].limits.max_speed = cfg.axes[i].max_speed.value_or(0);
            runtime[i].limits.max_accel = cfg.axes[i].max_accel.value_or(0);
            runtime[i].limits.max_jerk = cfg.axes[i].max_jerk.value_or(0);
            runtime[i].limits.mode = cfg.axes[i].trajectory;
            runtime[i].direction = cfg.axes[i].direction;
            if (cfg.axes[i].zero_counts) {
                runtime[i].zero = *cfg.axes[i].zero_counts;
                runtime[i].have_zero = true;
            }
        }
        if (axis_ok[i] && !allow_cfg)
            log_both(hooks, LOG_INFO, "axis", "allowMotion=false，连接后不会自动使能，命令使能也会被拒绝");
    }

    LinearRuntime linear{};
    if (cfg.has_linear)
        linear_load_from_config(linear, cfg.linear, lin_ok, realtime_ok);
    if (lin_ok && !cfg.linear.allow_motion)
        log_both(hooks, LOG_INFO, "linear", "allowMotion=false，连接后不会自动使能，命令使能也会被拒绝");
    if (lin_ok && !linear.peak_current_ok)
        log_both(hooks, LOG_ERROR, "linear", "峰值电流无效，周期内拒绝使能");

    LinearBusCtx lin_ctx{};
    lin_ctx.ok = lin_ok;
    lin_ctx.rt = &linear;
    lin_ctx.off_rx = lin_off_rx;
    lin_ctx.off_tx = lin_off_tx;
    lin_ctx.sc = lin_sc;
    lin_ctx.al_reg = lin_al_reg;
    lin_ctx.ring = lin_ring;

    uint32_t epoch = hooks.epoch ? hooks.epoch : 1;
    uint16_t hold_cw[2] = {0, 0};
    int32_t hold_target[2] = {0, 0};
    LinearPdoWrite hold_lin{};
    uint16_t last_al[4] = {0xffff, 0xffff, 0xffff, 0xffff};
    timespec wakeup{};
    clock_gettime(CLOCK_MONOTONIC, &wakeup);
    const uint32_t period = cfg.cycle_ns == 0 ? 1000000u : cfg.cycle_ns;
    const int32_t arrival_tol = app_arrival_tol_counts(cfg);
    {
        char buf[192];
        std::snprintf(buf, sizeof buf,
                      "到位窗口 %d counts（按显示小数位对应误差），连续 %d 周期后锁存",
                      (int)arrival_tol, kPositionArrivalStreak);
        log_both(hooks, LOG_INFO, "axis", buf);
    }
    /* 全体进 OP 等待约 15 秒，覆盖两轴各自可能 5 秒 DC 锁定，以及 IO 与 SAFEOP→OP。超时仍可按现逻辑重试一次。 */
    const uint32_t op_timeout_cycles = (15000000000ull / period) ? (uint32_t)(15000000000ull / period) : 15000u;
    const double op_timeout_s = (double)op_timeout_cycles * (double)period / 1e9;
    uint32_t cycle = 0;
    uint32_t wkc_ok = 0, wkc_bad = 0, late = 0;
    int64_t worst_ns = 0;
    uint16_t last_wc = 0;
    bool reached_op = false;
    bool op_timed_out = false;
    bool mode_req_sent[2] = {false, false};
    uint64_t mode_req_retry_ns[2] = {0, 0};
    uint64_t mode_req_log_ns[2] = {0, 0};
    const uint64_t kModeReqBackoffNs = 200000000ull; /* 失败后 200 ms 再读，避免每周期空转或猛敲 */
    const uint64_t kModeReqLogNs = 1000000000ull;
    set_phase(hooks, IGH_PHASE_CYCLING);
    {
        char waitmsg[160];
        std::snprintf(waitmsg, sizeof waitmsg,
                      "开始等待登记的从站全部进入 OP，超时设定 %.3f 秒", op_timeout_s);
        log_both(hooks, LOG_INFO, "master", waitmsg);
    }

    auto push_note = [&](LogSev sev, const char* text) {
        RtEvent ev{};
        ev.mono_ns = stiffness_mono_ns();
        ev.cycle = cycle;
        ev.kind = RT_NOTE;
        ev.sev = (uint8_t)sev;
        std::snprintf(ev.text, sizeof ev.text, "%s", text);
        rt_log_push(ev);
    };

    while (hooks.run && hooks.run->load(std::memory_order_acquire)) {
        wakeup.tv_nsec += (long)period;
        while (wakeup.tv_nsec >= 1000000000L) {
            wakeup.tv_nsec -= 1000000000L;
            wakeup.tv_sec += 1;
        }
        timespec now{};
        clock_gettime(CLOCK_MONOTONIC, &now);
        int64_t late_ns = ((int64_t)now.tv_sec - wakeup.tv_sec) * 1000000000ll
            + ((int64_t)now.tv_nsec - wakeup.tv_nsec);
        if (late_ns > 0) {
            ++late;
            if (late_ns > worst_ns) worst_ns = late_ns;
            wakeup = now;
            wakeup.tv_nsec += (long)period;
            while (wakeup.tv_nsec >= 1000000000L) {
                wakeup.tv_nsec -= 1000000000L;
                wakeup.tv_sec += 1;
            }
        }
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &wakeup, nullptr);
        ++cycle;
        uint64_t now_ns = (uint64_t)wakeup.tv_sec * 1000000000ull + (uint64_t)wakeup.tv_nsec;
        ecrt_master_application_time(master, now_ns);
        ecrt_master_receive(master);
        ecrt_domain_process(domain);
        ec_domain_state_t ds{};
        ecrt_domain_state(domain, &ds);
        bool exchange_ok = ds.wc_state == EC_WC_COMPLETE;
        if (exchange_ok) ++wkc_ok;
        else ++wkc_bad;
        last_wc = ds.working_counter;
        /* expected 存在于 IgH 的 working_counter 目标里，用 COMPLETE/INCOMPLETE 即可。 */
        if (ds.wc_state != EC_WC_COMPLETE && (cycle == 1 || cycle % 1000 == 0)) {
            RtEvent ev{};
            ev.mono_ns = now_ns;
            ev.cycle = cycle;
            ev.kind = RT_WKC;
            ev.sev = LOG_WARN;
            ev.a = ds.working_counter;
            ev.c = ds.wc_state;
            std::snprintf(ev.text, sizeof ev.text, "domain");
            rt_log_push(ev);
        }

        bool all_op = true;
        int needed = 0;
        bool mbx_busy_axis[2] = {false, false};
        for (int i = 0; i < 2; ++i) {
            if (!sc[i]) continue;
            ++needed;
            ec_slave_config_state_t st{};
            ecrt_slave_config_state(sc[i], &st);
            if (st.al_state != last_al[i]) {
                last_al[i] = st.al_state;
                RtEvent ev{};
                ev.mono_ns = now_ns;
                ev.cycle = cycle;
                ev.kind = RT_AL_STATE;
                ev.sev = st.operational ? LOG_INFO : LOG_WARN;
                ev.a = axis_ring[i];
                ev.b = st.al_state;
                ev.c = st.operational;
                ev.d = st.online;
                std::snprintf(ev.text, sizeof ev.text, "axis%d", i);
                rt_log_push(ev);
            }
            if (!st.operational) all_op = false;
            if (exchange_ok && runtime[i].present) {
                runtime[i].statusword = EC_READ_U16(pd + off_tx[i][1]);
                runtime[i].actual = EC_READ_S32(pd + off_tx[i][2]);
            }
            /* 快停 SDO 优先占用该从站邮箱；0x6061 放到全部进 OP 之后再读。 */
            if (qs_req[i] && runtime[i].qs_sdo_want) {
                ec_request_state_t qs = ecrt_sdo_request_state(qs_req[i]);
                if (qs == EC_REQUEST_UNUSED) {
                    uint8_t* d = ecrt_sdo_request_data(qs_req[i]);
                    if (d) {
                        EC_WRITE_U16(d, 0x0002);
                        ecrt_sdo_request_write(qs_req[i]);
                        runtime[i].qs_sdo_sent = true;
                        RtEvent ev{};
                        ev.mono_ns = now_ns; ev.cycle = cycle; ev.kind = RT_SDO; ev.a = 0x6040;
                        std::snprintf(ev.text, sizeof ev.text, "axis%d QS SDO 已发出", i);
                        rt_log_push(ev);
                    }
                    mbx_busy_axis[i] = true;
                } else if (qs == EC_REQUEST_BUSY) {
                    mbx_busy_axis[i] = true;
                } else if (qs == EC_REQUEST_SUCCESS) {
                    runtime[i].qs_sdo_ok = true;
                    runtime[i].qs_sdo_want = false;
                    RtEvent ev{};
                    ev.mono_ns = now_ns; ev.cycle = cycle; ev.kind = RT_SDO; ev.a = 0x6040;
                    ev.c = 0;
                    std::snprintf(ev.text, sizeof ev.text, "axis%d QS SDO 完成", i);
                    rt_log_push(ev);
                } else if (qs == EC_REQUEST_ERROR) {
                    uint32_t abort = 0; /* 1.6 sdo_request 无 abort 读取接口 */
                    runtime[i].qs_sdo_want = false; /* 不空转占邮箱；PDO 锁存仍在 */
                    RtEvent ev{};
                    ev.mono_ns = now_ns; ev.cycle = cycle; ev.kind = RT_SDO; ev.sev = LOG_WARN;
                    ev.a = 0x6040; ev.i0 = (int32_t)abort; ev.c = (uint16_t)qs;
                    std::snprintf(ev.text, sizeof ev.text, "axis%d QS SDO 失败", i);
                    rt_log_push(ev);
                }
            }
            if (al_reg[i] && !st.operational && (cycle == 1 || cycle % 1000 == 0 || st.al_state != last_al[i])) {
                ec_request_state_t rs = ecrt_reg_request_state(al_reg[i]);
                if (rs == EC_REQUEST_UNUSED) {
                    ecrt_reg_request_read(al_reg[i], 0x0134, 2);
                } else if (rs == EC_REQUEST_SUCCESS) {
                    const uint8_t* d = ecrt_reg_request_data(al_reg[i]);
                    if (d) al_code[i] = (uint16_t)(d[0] | (d[1] << 8));
                    if (al_code[i] && cycle % 200 == 0) {
                        RtEvent ev{};
                        ev.mono_ns = now_ns; ev.cycle = cycle; ev.kind = RT_AL_STATE; ev.sev = LOG_WARN;
                        ev.a = axis_ring[i]; ev.b = st.al_state; ev.c = al_code[i];
                        std::snprintf(ev.text, sizeof ev.text, "axis%d AL code=0x%04x", i, al_code[i]);
                        rt_log_push(ev);
                    }
                }
            }
        }
        if (io_sc) {
            ++needed;
            ec_slave_config_state_t st{};
            ecrt_slave_config_state(io_sc, &st);
            if (st.al_state != last_al[2]) {
                last_al[2] = st.al_state;
                RtEvent ev{};
                ev.mono_ns = now_ns;
                ev.cycle = cycle;
                ev.kind = RT_AL_STATE;
                ev.sev = st.operational ? LOG_INFO : LOG_WARN;
                ev.a = io_seen.ring;
                ev.b = st.al_state;
                ev.c = st.operational;
                ev.d = st.online;
                std::snprintf(ev.text, sizeof ev.text, "io");
                rt_log_push(ev);
            }
            if (!st.operational) all_op = false;
        }
        if (lin_sc) {
            ++needed;
            ec_slave_config_state_t st{};
            ecrt_slave_config_state(lin_sc, &st);
            if (st.al_state != last_al[3]) {
                last_al[3] = st.al_state;
                RtEvent ev{};
                ev.mono_ns = now_ns;
                ev.cycle = cycle;
                ev.kind = RT_AL_STATE;
                ev.sev = st.operational ? LOG_INFO : LOG_WARN;
                ev.a = lin_ring;
                ev.b = st.al_state;
                ev.c = st.operational;
                ev.d = st.online;
                std::snprintf(ev.text, sizeof ev.text, "linear");
                rt_log_push(ev);
            }
            if (!st.operational) all_op = false;
            if (exchange_ok && linear.present && lin_off_tx[1] >= 0) {
                linear.statusword = EC_READ_U16(pd + lin_off_tx[1]);
                linear.actual = EC_READ_S32(pd + lin_off_tx[2]);
                linear.error_code = EC_READ_U16(pd + lin_off_tx[0]);
                int8_t mode = (int8_t)EC_READ_U8(pd + lin_off_tx[4]);
                linear_update_mode(linear, mode);
            }
            if (lin_qs_req && linear.qs_sdo_want) {
                ec_request_state_t qs = ecrt_sdo_request_state(lin_qs_req);
                if (qs == EC_REQUEST_UNUSED) {
                    uint8_t* d = ecrt_sdo_request_data(lin_qs_req);
                    if (d) {
                        EC_WRITE_U16(d, 0x0002);
                        ecrt_sdo_request_write(lin_qs_req);
                        linear.qs_sdo_sent = true;
                    }
                } else if (qs == EC_REQUEST_SUCCESS) {
                    linear.qs_sdo_ok = true;
                    linear.qs_sdo_want = false;
                } else if (qs == EC_REQUEST_ERROR) {
                    linear.qs_sdo_want = false;
                }
            }
            if (lin_al_reg && !st.operational && (cycle == 1 || cycle % 1000 == 0 || st.al_state != last_al[3])) {
                ec_request_state_t rs = ecrt_reg_request_state(lin_al_reg);
                if (rs == EC_REQUEST_UNUSED) {
                    ecrt_reg_request_read(lin_al_reg, 0x0134, 2);
                } else if (rs == EC_REQUEST_SUCCESS) {
                    const uint8_t* d = ecrt_reg_request_data(lin_al_reg);
                    if (d) al_code[3] = (uint16_t)(d[0] | (d[1] << 8));
                }
            }
        }
        if (needed == 0) all_op = false;
        if (all_op && !reached_op) {
            reached_op = true;
            set_phase(hooks, IGH_PHASE_OPERATIONAL);
            const double elapsed_s = (double)cycle * (double)period / 1e9;
            std::snprintf(err, sizeof err,
                          "登记的从站均已进入 OP，用时 %.3f 秒（超时设定 %.3f 秒），周期交换有效 WC=%u",
                          elapsed_s, op_timeout_s, last_wc);
            log_both(hooks, LOG_INFO, "master", err);
            char note[80];
            std::snprintf(note, sizeof note, "all OP in %.3fs (limit %.3fs) WC=%u",
                          elapsed_s, op_timeout_s, last_wc);
            push_note(LOG_INFO, note);
        }
        /* 全部登记从站进 OP 后再读 0x6061。失败后间隔退避再重新发起，IgH 停在 ERROR 时不会自行回到 UNUSED。 */
        if (all_op) {
            for (int i = 0; i < 2; ++i) {
                if (!mode_req[i] || runtime[i].mode_confirmed || mbx_busy_axis[i])
                    continue;
                ec_request_state_t rs = ecrt_sdo_request_state(mode_req[i]);
                auto issue_mode_read = [&](const char* why, bool force_log) {
                    ecrt_sdo_request_read(mode_req[i]);
                    mode_req_sent[i] = true;
                    mode_req_retry_ns[i] = now_ns;
                    if (force_log || now_ns - mode_req_log_ns[i] >= kModeReqLogNs) {
                        mode_req_log_ns[i] = now_ns;
                        RtEvent ev{};
                        ev.mono_ns = now_ns; ev.cycle = cycle; ev.kind = RT_SDO; ev.a = 0x6061;
                        ev.sev = LOG_INFO;
                        std::snprintf(ev.text, sizeof ev.text, "axis%d 0x6061 回读已发出（%s）", i, why);
                        rt_log_push(ev);
                    }
                };
                if (rs == EC_REQUEST_UNUSED && !mode_req_sent[i]) {
                    issue_mode_read("全部进 OP", true);
                } else if (rs == EC_REQUEST_SUCCESS) {
                    const uint8_t* data = ecrt_sdo_request_data(mode_req[i]);
                    if (data && (int8_t)data[0] == 8) {
                        runtime[i].mode_confirmed = true;
                        if (runtime[i].allow_motion)
                            runtime[i].allow_motion = realtime_ok && runtime[i].dc_ready && cfg.axes[i].allow_motion;
                        RtEvent ev{};
                        ev.mono_ns = now_ns; ev.cycle = cycle; ev.kind = RT_SDO; ev.a = 0x6061;
                        ev.i0 = 0; ev.c = 0;
                        std::snprintf(ev.text, sizeof ev.text, "axis%d CSP=8", i);
                        rt_log_push(ev);
                    } else {
                        int8_t got = data ? (int8_t)data[0] : 0;
                        runtime[i].mode_confirmed = false;
                        mode_req_sent[i] = false;
                        if (now_ns - mode_req_retry_ns[i] >= kModeReqBackoffNs) {
                            issue_mode_read("读到非 CSP，退避后重试", false);
                            RtEvent ev{};
                            ev.mono_ns = now_ns; ev.cycle = cycle; ev.kind = RT_SDO; ev.sev = LOG_WARN;
                            ev.a = 0x6061; ev.i0 = got;
                            std::snprintf(ev.text, sizeof ev.text, "axis%d 0x6061=%d 不是CSP", i, (int)got);
                            rt_log_push(ev);
                        }
                    }
                } else if (rs == EC_REQUEST_ERROR) {
                    uint32_t abort = 0; /* 1.6 sdo_request 无 abort 读取接口 */
                    mode_req_sent[i] = false;
                    if (now_ns - mode_req_retry_ns[i] >= kModeReqBackoffNs) {
                        /* 必须再次 ecrt_sdo_request_read，否则请求一直停在 ERROR。 */
                        issue_mode_read("上次失败，退避后重试", false);
                        RtEvent ev{};
                        ev.mono_ns = now_ns; ev.cycle = cycle; ev.kind = RT_SDO; ev.sev = LOG_WARN;
                        ev.a = 0x6061; ev.i0 = (int32_t)abort; ev.c = (uint16_t)rs;
                        std::snprintf(ev.text, sizeof ev.text, "axis%d 0x6061 回读失败，已重新发起", i);
                        rt_log_push(ev);
                    }
                }
            }
        }
        if (!reached_op && cycle == op_timeout_cycles) {
            char a0[32], a1[32], io[32];
            const double elapsed_s = (double)cycle * (double)period / 1e9;
            std::snprintf(a0, sizeof a0, "0x%x/code=0x%x", last_al[0], al_code[0]);
            if (last_al[1] == 0xffff)
                std::snprintf(a1, sizeof a1, "未配置");
            else
                std::snprintf(a1, sizeof a1, "0x%x/code=0x%x", last_al[1], al_code[1]);
            std::snprintf(io, sizeof io, "0x%x", last_al[2] == 0xffff ? 0 : last_al[2]);
            std::snprintf(err, sizeof err,
                          "未全部进入 OP（已等待 %.3f 秒，超时设定 %.3f 秒；WC=%u wc_state=%u al轴0=%s 轴1=%s IO=%s），将释放主站%s",
                          elapsed_s, op_timeout_s, last_wc, ds.wc_state, a0, a1, io,
                          (attempt == 0 && !hook_cancelled(hooks)) ? "并重试一次" : "");
            RtEvent evto{};
            evto.mono_ns = now_ns;
            evto.cycle = cycle;
            evto.kind = RT_NOTE;
            evto.sev = LOG_ERROR;
            std::snprintf(evto.text, sizeof evto.text,
                          "OP timeout elapsed=%.3fs limit=%.3fs wc=%u al=%x/%x/%x",
                          elapsed_s, op_timeout_s, last_wc, last_al[0], last_al[1], last_al[2]);
            rt_log_push(evto);
            log_both(hooks, LOG_ERROR, "master", err);
            op_timed_out = true;
            /* 第一次超时不把 GUI 打成 FAILED，否则会 stopJoin 掉计划中的重试。 */
            if (!(attempt == 0 && !hook_cancelled(hooks))) {
                fail_reason(hooks, err);
                set_phase(hooks, IGH_PHASE_FAILED);
            } else {
                fail_reason(hooks, err); /* 日志用，重试成功后由周期进入 OP */
            }
            break;
        }

        MotionCmd batch[9];
        int n = 0;
        if (hooks.qs_mask) {
            uint8_t qsm = hooks.qs_mask->exchange(0);
            if (qsm) {
                batch[n].epoch = epoch;
                batch[n].type = CMD_QUICKSTOP;
                batch[n].axis_mask = qsm;
                batch[n].deadline_ns = 0;
                batch[n].seq = 0;
                ++n;
            }
        }
        if (hooks.cmds) {
            while (n < 8 && hooks.cmds->pop(batch[n])) ++n;
        }
        CycleStepResult step{};
        cycle_apply_cmds(runtime, batch, n, epoch, now_ns, hooks.custom, step, &vm, &linear);
        cycle_observe_status(runtime, now_ns, 2000000000ull, step, &linear);
        cycle_update_target_flags(runtime, arrival_tol, kPositionArrivalStreak);
        for (int k = 0; k < step.nresults; ++k) {
            RtEvent ev{};
            ev.mono_ns = now_ns;
            ev.cycle = cycle;
            ev.kind = RT_CMD_ACK;
            ev.sev = (step.results[k].ack == ACK_APPLIED || step.results[k].ack == ACK_CONFIRMED) ? LOG_INFO : LOG_WARN;
            ev.a = (uint16_t)step.results[k].seq;
            ev.b = (uint16_t)step.results[k].ack;
            ev.c = (uint16_t)epoch;
            ev.d = (uint16_t)((step.results[k].type << 8) | step.results[k].axis_mask);
            ev.i0 = step.results[k].reason;
            std::snprintf(ev.text, sizeof ev.text, "%s %s mask=%u %s",
                          cmd_type_name(step.results[k].type),
                          cmd_ack_name(step.results[k].ack),
                          step.results[k].axis_mask,
                          (step.results[k].ack == ACK_REJECTED) ? cmd_reject_name(step.results[k].reason) : "");
            rt_log_push(ev);
        }
        if (hooks.push_results && step.nresults > 0)
            hooks.push_results(hooks.ctx, step.results, step.nresults);
        cycle_emit(runtime, period / 1e9, 1, hooks.custom, step, &vm, &linear);
        SafetyHooks safety = null_safety_hooks();
        safety.request_safety_stop(safety.ctx);
        safety.check_limits(safety.ctx, nullptr);
        safety.check_force(safety.ctx, nullptr);
        for (int i = 0; i < 2; ++i) {
            if (!runtime[i].present) continue;
            if (step.axis[i].live) {
                hold_cw[i] = step.axis[i].controlword;
                hold_target[i] = step.axis[i].target;
            }
            if (runtime[i].qs_latched && cia402_state_from_statusword(runtime[i].statusword) == CIA402_OPERATION_ENABLED)
                hold_cw[i] = 0x0002;
            /* 未请求使能时保持控制字为禁用/快停路径产生的值，绝不主动写 0x0080 复位。 */
            EC_WRITE_U16(pd + off_rx[i][0], hold_cw[i]);
            EC_WRITE_S32(pd + off_rx[i][1], hold_target[i]);
            EC_WRITE_U16(pd + off_rx[i][2], 0);
        }
        if (lin_ok && lin_off_rx[0] >= 0) {
            if (step.linear.live)
                hold_lin = step.linear;
            if (linear.qs_latched && cia402_state_from_statusword(linear.statusword) == CIA402_OPERATION_ENABLED)
                hold_lin.controlword = 0x0002;
            EC_WRITE_U16(pd + lin_off_rx[0], hold_lin.controlword);
            EC_WRITE_S32(pd + lin_off_rx[1], hold_lin.target_pos);
            EC_WRITE_U32(pd + lin_off_rx[2], hold_lin.profile_vel);
            EC_WRITE_U32(pd + lin_off_rx[3], hold_lin.profile_acc);
            EC_WRITE_U32(pd + lin_off_rx[4], hold_lin.profile_dec);
            EC_WRITE_S32(pd + lin_off_rx[5], hold_lin.target_vel);
            EC_WRITE_U8(pd + lin_off_rx[6], (uint8_t)hold_lin.mode);
        }
        if (io_rx >= 0) EC_WRITE_U8(pd + io_rx, 0);
        BusSnapshot snap{};
        snap.sim = false;
        snap.exchange_ok = exchange_ok;
        snap.working_counter = ds.working_counter;
        snap.cycle = cycle;
        snap.motion_allowed = false;
        snap.epoch = epoch;
        snap.all_slaves_op = reached_op && all_op;
        for (int i = 0; i < 2; ++i) {
            snap.actual[i] = runtime[i].actual;
            snap.target[i] = runtime[i].desired_goal;
            snap.zero[i] = runtime[i].zero;
            snap.have_zero[i] = runtime[i].have_zero;
            snap.move_seq[i] = runtime[i].move_seq;
            snap.zero_seq[i] = runtime[i].zero_seq;
            snap.statusword[i] = runtime[i].statusword;
            snap.controlword[i] = hold_cw[i];
            snap.cia_state[i] = (uint8_t)cia402_state_from_statusword(runtime[i].statusword);
            snap.axis_enabled[i] = runtime[i].enabled;
            snap.axis_on[i] = runtime[i].present && exchange_ok;
            snap.mode_ok[i] = runtime[i].mode_confirmed;
            snap.operation_enabled[i] = cia402_state_from_statusword(runtime[i].statusword) == CIA402_OPERATION_ENABLED;
            snap.qs_latched[i] = runtime[i].qs_latched;
            snap.qs_active[i] = cia402_state_from_statusword(runtime[i].statusword) == CIA402_QUICK_STOP;
            snap.fault[i] = cia402_state_from_statusword(runtime[i].statusword) == CIA402_FAULT
                || cia402_state_from_statusword(runtime[i].statusword) == CIA402_FAULT_REACTION;
            snap.at_target[i] = axis_target_reached(runtime[i], 5);
            snap.running[i] = snap.operation_enabled[i] && !snap.at_target[i] && runtime[i].move_outstanding;
            snap.al_state[i] = (uint8_t)last_al[i];
            snap.al_status_code[i] = al_code[i];
            snap.pdo_valid[i] = exchange_ok && runtime[i].present && reached_op;
            if (snap.pdo_valid[i] && off_tx[i][0] >= 0)
                snap.error_code[i] = EC_READ_U16(pd + off_tx[i][0]);
            if (runtime[i].allow_motion && runtime[i].mode_confirmed && realtime_ok)
                snap.motion_allowed = true;
        }
        snap.al_state[2] = (uint8_t)last_al[2];
        snap.al_status_code[2] = al_code[2];
        snap.al_state[3] = (uint8_t)last_al[3];
        snap.al_status_code[3] = al_code[3];
        if (cfg.has_linear) {
            linear_fill_snap(snap, linear, &hold_lin);
            snap.linear.pdo_valid = exchange_ok && linear.present && reached_op;
            if (hold_lin.live)
                snap.linear.controlword = hold_lin.controlword;
        }
        if (exchange_ok && io_vma0 >= 0 && io_sc) {
            snap.io_on = true;
            for (int c = 0; c < 2; ++c) {
                const double vma = (double)EC_READ_REAL(pd + io_vma0 + ae_vma_offset_from_vma0(c));
                CubicCoef k;
                k.scale = cfg.io.ch[c].scale;
                k.a = cfg.io.ch[c].a;
                k.b = cfg.io.ch[c].b;
                k.c = cfg.io.ch[c].c;
                k.d = cfg.io.ch[c].d;
                ForceTriple y = force_from_vma(vma, k);
                snap.force_raw[c] = y.raw;
                snap.force_x[c] = y.x;
                snap.force_y[c] = y.y;
                snap.force_ok[c] = y.finite;
                if (!y.finite) {
                    RtEvent ev{};
                    ev.mono_ns = now_ns;
                    ev.cycle = cycle;
                    ev.kind = RT_INVALID_SAMPLE;
                    ev.sev = LOG_WARN;
                    ev.a = (uint16_t)c;
                    std::snprintf(ev.text, sizeof ev.text, "ch%d 非有限校准结果", c);
                    rt_log_push(ev);
                }
            }
        } else if (io_vma0 >= 0 && !exchange_ok && (cycle % 1000 == 0)) {
            RtEvent ev{};
            ev.mono_ns = now_ns;
            ev.cycle = cycle;
            ev.kind = RT_INVALID_SAMPLE;
            ev.sev = LOG_WARN;
            ev.a = (uint16_t)ds.working_counter;
            std::snprintf(ev.text, sizeof ev.text, "WKC不完整，IO不作为有效采样");
            rt_log_push(ev);
        }
        if (hooks.publish) {
            snap.master_s = vm.s_cmd;
            hooks.publish(hooks.ctx, snap);
        }
        if (any_dc) {
            ecrt_master_sync_reference_clock_to(master, now_ns);
            ecrt_master_sync_slave_clocks(master);
        }
        ecrt_domain_queue(domain);
        ecrt_master_send(master);

        if (cycle % 1000 == 0) {
            RtEvent ev{};
            ev.mono_ns = now_ns;
            ev.cycle = cycle;
            ev.kind = RT_CYCLE_SUMMARY;
            ev.a = 1000;
            ev.b = (uint16_t)(wkc_ok > 65535 ? 65535 : wkc_ok);
            ev.c = (uint16_t)(wkc_bad > 65535 ? 65535 : wkc_bad);
            ev.d = (uint16_t)(late > 65535 ? 65535 : late);
            ev.i0 = (int32_t)(worst_ns / 1000);
            wkc_ok = wkc_bad = late = 0;
            worst_ns = 0;
            rt_log_push(ev);
        }
    }

    bool al_left_op = true;
    if (activated && pd) {
        cyclic_drop_enable(master, domain, pd, runtime, off_rx, off_tx, io_rx, period, any_dc, hooks, &lin_ctx);
        al_left_op = cyclic_leave_op(master, domain, pd, runtime, off_rx, off_tx, io_rx, period, any_dc,
                                     sc, io_sc, al_reg, io_al_reg, axis_ring, io_seen.ring,
                                     cfg.master_index, hooks, &lin_ctx);
    }
    if (fifo) {
        sched_param sp{};
        sp.sched_priority = 0;
        sched_setscheduler(0, SCHED_OTHER, &sp);
    }
    if (!reached_op) {
        const unsigned nslaves = slave_count_of(master);
        for (unsigned si = 0; si < nslaves; ++si) {
            ec_slave_info_t info{};
            if (ecrt_master_get_slave(master, si, &info) != 0) continue;
            std::snprintf(err, sizeof err,
                          "退出时从站 pos=%u alias=%u al=0x%02x err_flag=%u name=%s",
                          si, info.alias, info.al_state, info.error_flag, info.name);
            log_both(hooks, LOG_WARN, "master", err);
        }
        /* 不再调用 ecrt_master_reset()：它会把 requested_state 重新设为 OP，
         * 抵消上面刚发出的 PREOP 请求，随后 deactivate 仍可能在 OP 下停掉过程数据。 */
    }
    const bool cancelled = hook_cancelled(hooks);
    release_master_logged(master, activated, hooks,
                         cancelled,
                         reached_op ? "周期结束" : (op_timed_out ? "等待 OP 超时" : "未进入 OP"),
                         activated && !al_left_op);
    if (cancelled) {
        if (hooks.phase && hooks.phase->load() != IGH_PHASE_FAILED)
            set_phase(hooks, IGH_PHASE_STOPPED);
        return 3;
    }
    if (reached_op) {
        if (hooks.phase && hooks.phase->load() != IGH_PHASE_FAILED)
            set_phase(hooks, IGH_PHASE_STOPPED);
        return 0;
    }
    if (op_timed_out && attempt == 0) {
        /* 保持非 FAILED，交给 igh_session_main 重试。 */
        return 2;
    }
    set_phase(hooks, IGH_PHASE_FAILED);
    return 1;
}

int igh_session_main(const AppJson& cfg, IghHooks hooks)
{
    int rc = igh_session_attempt(cfg, hooks, 0);
    if (rc == 3) return 3;
    if (rc == 2 && !hook_cancelled(hooks)) {
        log_both(hooks, LOG_WARN, "master", "第一次未进入 OP，释放后分段等待最多 300ms 再申请主站重试一次（不重启 IgH 服务）");
        for (int i = 0; i < 6 && !hook_cancelled(hooks); ++i) {
            struct timespec ts{};
            ts.tv_nsec = 50000000L;
            nanosleep(&ts, nullptr);
        }
        if (hook_cancelled(hooks)) {
            set_phase(hooks, IGH_PHASE_STOPPED);
            return 3;
        }
        rc = igh_session_attempt(cfg, hooks, 1);
        if (rc == 2) rc = 1;
    } else if (rc == 2) {
        set_phase(hooks, IGH_PHASE_STOPPED);
        rc = 3;
    }
    return rc;
}

#endif
