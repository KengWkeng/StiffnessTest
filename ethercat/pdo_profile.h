#ifndef STIFFNESS_PDO_PROFILE_H
#define STIFFNESS_PDO_PROFILE_H

#include <stdint.h>

/* 截图目标映射。现场默认是 13/23 字节，实现必须显式重映射，不能按默认偏移读。
   0x60BC 的位宽按计划取 32 位，实机尚未验证。 */

enum {
    SERVO_RPDO_INDEX = 0x1600,
    SERVO_TPDO_INDEX = 0x1A00,
    SERVO_RPDO_BYTES = 8,
    SERVO_TPDO_BYTES = 22
};

enum {
    OFF_6040 = 0,
    OFF_607A = 2,
    OFF_60B8 = 6,
    OFF_603F = 0,
    OFF_6041 = 2,
    OFF_6064 = 4,
    OFF_60BC = 8,
    OFF_60B9 = 12,
    OFF_60BA = 14,
    OFF_60FD = 18
};

struct PdoEntry {
    uint16_t index;
    uint8_t subindex;
    uint8_t bitlen;
};

/* RPDO：6040:00 U16，607A:00 I32，60B8:00 U16。 */
inline const PdoEntry* servo_rpdo(int* n)
{
    static const PdoEntry e[] = {
        {0x6040, 0, 16},
        {0x607A, 0, 32},
        {0x60B8, 0, 16},
    };
    *n = 3;
    return e;
}

/* TPDO：603F:00 U16，6041:00 U16，6064:00 I32，60BC:00 I32（位宽待现场验证），
   60B9:00 U16，60BA:00 I32，60FD:00 U32。 */
inline const PdoEntry* servo_tpdo(int* n)
{
    static const PdoEntry e[] = {
        {0x603F, 0, 16},
        {0x6041, 0, 16},
        {0x6064, 0, 32},
        {0x60BC, 0, 32},
        {0x60B9, 0, 16},
        {0x60BA, 0, 32},
        {0x60FD, 0, 32},
    };
    *n = 7;
    return e;
}

inline int pdo_bytes(const PdoEntry* e, int n)
{
    int bits = 0;
    for (int i = 0; i < n; ++i) bits += e[i].bitlen;
    return bits / 8;
}

/* AE0830，槽偏移 0。Rx：NC 1 bit + 15 bit = 2 字节。
   Tx：十进制子索引 1..8 为 INT16，9..16 为 REAL32。通道 1 的 REAL 是 0x6000:0A。 */
enum {
    AE_VENDOR = 0x00000B95,
    AE_PRODUCT = 0x00000000,
    AE_REVISION = 0x01010116,
    AE_MODULE_IDENT = 0x04110830,
    AE_RX_BYTES = 2,
    AE_TX_BYTES = 48,
    AE_VAL_COUNT = 8
};

inline int ae_val_offset(int channel) { return channel * 2; }
inline int ae_vma_offset(int channel) { return 16 + channel * 4; }

/* 通道 0 → 子索引 0x01；通道 1 → 子索引 0x02。REAL：通道 0 为 0x09，通道 1 为 0x0A。 */
inline uint8_t ae_val_subindex(int channel) { return (uint8_t)(channel + 1); }
inline uint8_t ae_vma_subindex(int channel) { return (uint8_t)(channel + 9); }

#endif
