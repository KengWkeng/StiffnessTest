#include "igh_session.h"

#include "force_calib.h"
#include "pdo_profile.h"
#include "safety_hooks.h"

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
#include <time.h>
#include <errno.h>

namespace {

void log(IghHooks& h, const char* text)
{
    if (h.log) h.log(h.ctx, text);
}

struct SeenSlave {
    bool found = false;
    uint16_t ring = 0;
    uint32_t vendor = 0;
    uint32_t product = 0;
    uint32_t revision = 0;
};

/* 只在激活前调用。ecrt_master_get_slave 是阻塞接口，不能放进周期循环。 */
bool scan_alias(ec_master_t* master, uint16_t alias, SeenSlave& out)
{
    for (uint16_t i = 0; i < 64; ++i) {
        ec_slave_info_t info;
        std::memset(&info, 0, sizeof info);
        if (ecrt_master_get_slave(master, i, &info) < 0) break;
        if (info.alias != alias) continue;
        out.found = true;
        out.ring = i;
        out.vendor = info.vendor_id;
        out.product = info.product_code;
        out.revision = info.revision_number;
        return true;
    }
    return false;
}

bool config_servo(ec_master_t* master, ec_domain_t* domain, const AxisJson& ax, ec_slave_config_t** sc_out, int off_rx[3], int off_tx[7], char* err, int err_n)
{
    *sc_out = ecrt_master_slave_config(master, *ax.alias, 0, ax.vendor.value(), ax.product.value());
    if (!*sc_out) {
        std::snprintf(err, err_n, "轴 alias %u 无法配置", *ax.alias);
        return false;
    }
    int nrx = 0, ntx = 0;
    const PdoEntry* rx = servo_rpdo(&nrx);
    const PdoEntry* tx = servo_tpdo(&ntx);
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
        std::snprintf(err, err_n, "轴 alias %u PDO 重映射被拒绝", *ax.alias);
        return false;
    }
    if (ax.dc) {
        if (ecrt_slave_config_dc(*sc_out, ax.dc->assign_activate, ax.dc->sync0_cycle_ns,
                                 ax.dc->sync0_shift_ns, 0, 0)) {
            std::snprintf(err, err_n, "轴 alias %u DC 配置失败", *ax.alias);
            return false;
        }
    }
    const uint16_t rx_idx[3] = {0x6040, 0x607A, 0x60B8};
    const uint16_t tx_idx[7] = {0x603F, 0x6041, 0x6064, 0x60BC, 0x60B9, 0x60BA, 0x60FD};
    for (int i = 0; i < 3; ++i) {
        unsigned bit = 0;
        off_rx[i] = ecrt_slave_config_reg_pdo_entry(*sc_out, rx_idx[i], 0, domain, &bit);
        if (off_rx[i] < 0) return false;
    }
    for (int i = 0; i < 7; ++i) {
        unsigned bit = 0;
        off_tx[i] = ecrt_slave_config_reg_pdo_entry(*sc_out, tx_idx[i], 0, domain, &bit);
        if (off_tx[i] < 0) return false;
    }
    if (off_rx[1] != off_rx[0] + 2 || off_rx[2] != off_rx[0] + 6) {
        std::snprintf(err, err_n, "轴 alias %u RPDO 偏移不是 8 字节截图布局", *ax.alias);
        return false;
    }
    if (off_tx[3] != off_tx[0] + 8 || off_tx[6] != off_tx[0] + 18) {
        std::snprintf(err, err_n, "轴 alias %u TPDO 偏移不是计划中的 22 字节布局", *ax.alias);
        return false;
    }
    return true;
}

bool identity_ok(const SeenSlave& seen, uint32_t vendor, uint32_t product, uint32_t revision)
{
    return seen.vendor == vendor && seen.product == product && seen.revision == revision;
}

} // namespace

int igh_session_main(const AppJson& cfg, IghHooks hooks)
{
    ec_master_t* master = ecrt_request_master((unsigned)cfg.master_index);
    if (!master) {
        log(hooks, "无法申请 IgH 主站");
        return 1;
    }
    ec_slave_config_t* sc[2] = {nullptr, nullptr};
    int off_rx[2][3] = {};
    int off_tx[2][7] = {};
    bool axis_ok[2] = {false, false};
    uint16_t axis_ring[2] = {0, 0};
    bool any_dc = false;
    char err[180];
    int enabled_ecat = 0;

    for (int i = 0; i < cfg.axes.size() && i < 2; ++i) {
        if (!cfg.axes[i].enabled) continue;
        ++enabled_ecat;
        SeenSlave seen;
        if (!cfg.axes[i].alias || !scan_alias(master, *cfg.axes[i].alias, seen)) {
            std::snprintf(err, sizeof err, "轴 alias %u 不在线上，本会话不登记", cfg.axes[i].alias.value_or(0));
            log(hooks, err);
            continue;
        }
        if (!cfg.axes[i].vendor || !cfg.axes[i].product || !cfg.axes[i].revision ||
            !identity_ok(seen, *cfg.axes[i].vendor, *cfg.axes[i].product, *cfg.axes[i].revision)) {
            std::snprintf(err, sizeof err, "轴 alias %u 身份与配置不一致，不登记", *cfg.axes[i].alias);
            log(hooks, err);
            continue;
        }
    }

    bool want_io = cfg.io.enabled && cfg.io.alias && cfg.io.vendor && cfg.io.product && cfg.io.revision && cfg.io.module_ident;
    SeenSlave io_seen;
    bool io_identity_ok = false;
    if (cfg.io.enabled) {
        ++enabled_ecat;
        if (!want_io || !scan_alias(master, *cfg.io.alias, io_seen) ||
            !identity_ok(io_seen, *cfg.io.vendor, *cfg.io.product, *cfg.io.revision)) {
            log(hooks, "IO 不在线上或身份不一致，本会话不登记");
        } else {
            uint8_t raw[4] = {};
            size_t got = 0;
            uint32_t abort = 0;
            uint8_t sub = (uint8_t)(cfg.io.slot + 1);
            int rc = ecrt_master_sdo_upload(master, io_seen.ring, 0xF030, sub, raw, sizeof raw, &got, &abort);
            uint32_t ident = (uint32_t)raw[0] | ((uint32_t)raw[1] << 8) | ((uint32_t)raw[2] << 16) | ((uint32_t)raw[3] << 24);
            if (rc != 0 || got < 4 || ident != *cfg.io.module_ident) {
                std::snprintf(err, sizeof err, "IO 0xF030:%02X 模块身份未确认，不登记", sub);
                log(hooks, err);
            } else {
                io_identity_ok = true;
            }
        }
    }

    ec_domain_t* domain = ecrt_master_create_domain(master);
    if (!domain) {
        ecrt_release_master(master);
        log(hooks, "无法创建过程数据域");
        return 1;
    }

    for (int i = 0; i < cfg.axes.size() && i < 2; ++i) {
        if (!cfg.axes[i].enabled || !cfg.axes[i].alias) continue;
        SeenSlave seen;
        if (!scan_alias(master, *cfg.axes[i].alias, seen)) continue;
        if (!cfg.axes[i].vendor || !cfg.axes[i].product || !cfg.axes[i].revision) continue;
        if (!identity_ok(seen, *cfg.axes[i].vendor, *cfg.axes[i].product, *cfg.axes[i].revision))
            continue;
        if (!config_servo(master, domain, cfg.axes[i], &sc[i], off_rx[i], off_tx[i], err, sizeof err)) {
            log(hooks, err);
            ecrt_release_master(master);
            return 1;
        }
        axis_ok[i] = true;
        axis_ring[i] = seen.ring;
        if (cfg.axes[i].dc) any_dc = true;
    }

    ec_slave_config_t* io_sc = nullptr;
    int io_rx = -1, io_val0 = -1, io_vma0 = -1;
    if (io_identity_ok) {
        io_sc = ecrt_master_slave_config(master, *cfg.io.alias, 0, cfg.io.vendor.value(), cfg.io.product.value());
        if (!io_sc) {
            log(hooks, "IO 别名无法配置");
            ecrt_release_master(master);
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
            log(hooks, "IO PDO 配置失败");
            ecrt_release_master(master);
            return 1;
        }
        unsigned bit = 0;
        io_rx = ecrt_slave_config_reg_pdo_entry(io_sc, 0x7000, 1, domain, &bit);
        io_val0 = ecrt_slave_config_reg_pdo_entry(io_sc, 0x6000, 0x01, domain, &bit);
        io_vma0 = ecrt_slave_config_reg_pdo_entry(io_sc, 0x6000, 0x09, domain, &bit);
        if (io_val0 < 0 || io_vma0 < 0 || io_vma0 != io_val0 + 16) {
            log(hooks, "IO 通道偏移与 ESI 48 字节布局不一致");
            ecrt_release_master(master);
            return 1;
        }
    }

    bool any_registered = axis_ok[0] || axis_ok[1] || io_sc != nullptr;
    if (!any_registered) {
        log(hooks, enabled_ecat ? "启用的 EtherCAT 从站都没有登记进域" : "没有启用的 EtherCAT 从站");
        ecrt_release_master(master);
        return 1;
    }

    if (ecrt_master_activate(master)) {
        log(hooks, "主站激活失败");
        ecrt_release_master(master);
        return 1;
    }
    uint8_t* pd = ecrt_domain_data(domain);
    bool realtime_ok = true;
    if (cfg.rt.mlock) {
        if (mlockall(MCL_CURRENT | MCL_FUTURE) != 0) realtime_ok = false;
    }
    /* 阻塞 SDO 在进入 FIFO 之前。不在周期里调用。 */
    bool mode_ok[2] = {false, false};
    for (int i = 0; i < 2; ++i) {
        if (!axis_ok[i]) continue;
        uint8_t eight = 8;
        uint32_t abort = 0;
        ecrt_master_sdo_download(master, axis_ring[i], 0x6060, 0, &eight, 1, &abort);
        uint8_t disp = 0;
        size_t got = 0;
        if (ecrt_master_sdo_upload(master, axis_ring[i], 0x6061, 0, &disp, 1, &got, &abort) == 0 && disp == 8)
            mode_ok[i] = true;
        else
            log(hooks, "0x6061 尚未确认 CSP=8，轴可交换但不可运行使能");
    }
    bool fifo = false;
    if (realtime_ok) {
        sched_param sp{};
        sp.sched_priority = cfg.rt.fifo_priority;
        if (sched_setscheduler(0, SCHED_FIFO, &sp) != 0) realtime_ok = false;
        else fifo = true;
        if (cfg.rt.cpu_affinity) {
            cpu_set_t set;
            CPU_ZERO(&set);
            CPU_SET(*cfg.rt.cpu_affinity, &set);
            if (sched_setaffinity(0, sizeof set, &set) != 0) realtime_ok = false;
        }
    }
    if (!realtime_ok) log(hooks, "实时权限不足：只做数据交换，不开放运行使能");

    AxisRuntime runtime[2];
    for (int i = 0; i < 2; ++i) {
        runtime[i].enabled = i < cfg.axes.size() && cfg.axes[i].enabled;
        runtime[i].present = axis_ok[i];
        runtime[i].mode_confirmed = mode_ok[i];
        runtime[i].dc_ready = i < cfg.axes.size() && cfg.axes[i].dc.has_value();
        runtime[i].allow_motion = realtime_ok && mode_ok[i] && runtime[i].dc_ready;
        if (i < cfg.axes.size()) {
            runtime[i].limits.max_speed = cfg.axes[i].max_speed.value_or(0);
            runtime[i].limits.max_accel = cfg.axes[i].max_accel.value_or(0);
            runtime[i].limits.max_jerk = cfg.axes[i].max_jerk.value_or(0);
            runtime[i].limits.mode = cfg.axes[i].trajectory;
        }
    }
    uint32_t epoch = 1;
    uint16_t hold_cw[2] = {0, 0};
    int32_t hold_target[2] = {0, 0};
    timespec wakeup{};
    clock_gettime(CLOCK_MONOTONIC, &wakeup);
    const uint32_t period = cfg.cycle_ns == 0 ? 1000000u : cfg.cycle_ns;
    while (hooks.run->load(std::memory_order_acquire)) {
        wakeup.tv_nsec += period;
        while (wakeup.tv_nsec >= 1000000000L) {
            wakeup.tv_nsec -= 1000000000L;
            wakeup.tv_sec += 1;
        }
        timespec now{};
        clock_gettime(CLOCK_MONOTONIC, &now);
        if ((now.tv_sec > wakeup.tv_sec) || (now.tv_sec == wakeup.tv_sec && now.tv_nsec > wakeup.tv_nsec)) {
            wakeup = now;
            wakeup.tv_nsec += period;
            while (wakeup.tv_nsec >= 1000000000L) {
                wakeup.tv_nsec -= 1000000000L;
                wakeup.tv_sec += 1;
            }
        }
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &wakeup, nullptr);
        uint64_t now_ns = (uint64_t)wakeup.tv_sec * 1000000000ull + (uint64_t)wakeup.tv_nsec;
        ecrt_master_application_time(master, now_ns);
        ecrt_master_receive(master);
        ecrt_domain_process(domain);
        ec_domain_state_t ds{};
        ecrt_domain_state(domain, &ds);
        bool exchange_ok = ds.wc_state == EC_WC_COMPLETE;
        if (exchange_ok) {
            for (int i = 0; i < 2; ++i) {
                if (!runtime[i].present) continue;
                runtime[i].statusword = EC_READ_U16(pd + off_tx[i][1]);
                runtime[i].actual = EC_READ_S32(pd + off_tx[i][2]);
            }
        }
        MotionCmd batch[8];
        int n = 0;
        while (n < 8 && hooks.cmds->pop(batch[n])) ++n;
        CycleStepResult step{};
        cycle_apply_cmds(runtime, batch, n, epoch, now_ns, hooks.custom, step);
        if (exchange_ok) cycle_emit(runtime, period / 1e9, 1, hooks.custom, step);
        SafetyHooks safety = null_safety_hooks();
        safety.request_safety_stop(safety.ctx);
        safety.check_limits(safety.ctx, nullptr);
        safety.check_force(safety.ctx, nullptr);
        for (int i = 0; i < 2; ++i) {
            if (!runtime[i].present) continue;
            if (exchange_ok && step.axis[i].live) {
                hold_cw[i] = step.axis[i].controlword;
                hold_target[i] = step.axis[i].target;
            }
            EC_WRITE_U16(pd + off_rx[i][0], hold_cw[i]);
            EC_WRITE_S32(pd + off_rx[i][1], hold_target[i]);
            EC_WRITE_U16(pd + off_rx[i][2], 0);
        }
        if (io_rx >= 0) EC_WRITE_U8(pd + io_rx, 0);
        BusSnapshot snap{};
        snap.sim = false;
        snap.exchange_ok = exchange_ok;
        snap.motion_allowed = realtime_ok;
        for (int i = 0; i < 2; ++i) {
            snap.actual[i] = runtime[i].actual;
            snap.axis_enabled[i] = runtime[i].enabled;
            snap.axis_on[i] = runtime[i].present;
            snap.mode_ok[i] = runtime[i].mode_confirmed;
        }
        if (exchange_ok && io_val0 >= 0) {
            snap.io_on = true;
            for (int c = 0; c < 2; ++c) {
                int16_t raw = EC_READ_S16(pd + io_val0 + ae_val_offset(c));
                CubicCoef k;
                k.scale = cfg.io.ch[c].scale;
                k.a = cfg.io.ch[c].a;
                k.b = cfg.io.ch[c].b;
                k.c = cfg.io.ch[c].c;
                k.d = cfg.io.ch[c].d;
                ForceTriple y = force_chain(raw, k);
                snap.force_raw[c] = y.raw;
                snap.force_x[c] = y.x;
                snap.force_y[c] = y.y;
                snap.force_ok[c] = y.finite;
            }
        }
        if (hooks.publish) hooks.publish(hooks.ctx, snap);
        if (any_dc) {
            ecrt_master_sync_reference_clock_to(master, now_ns);
            ecrt_master_sync_slave_clocks(master);
        }
        ecrt_domain_queue(domain);
        ecrt_master_send(master);
    }
    if (fifo) {
        sched_param sp{};
        sp.sched_priority = 0;
        sched_setscheduler(0, SCHED_OTHER, &sp);
    }
    ecrt_release_master(master);
    return 0;
}

#endif
