#ifndef STIFFNESS_PDO_PROFILE_H
#define STIFFNESS_PDO_PROFILE_H

#include <stdint.h>

/* SV660N 可变过程数据（ESI / 对象字典默认值，不是手册 6.3.1 节表格顺序）：
   RxPDO 0x1600（SM2，8 字节，Fixed=0 可写），TxPDO 0x1A00（SM3，22 字节，Fixed=0 可写）。
   出厂上电分配仍是 0x1701/0x1B01，激活前必须改分配并写入这两张映射。
   软件仍只使用 0x6040/0x607A/0x60B8 与 0x603F/0x6041/0x6064/0x60B9/0x60BA/0x60BC/0x60FD。
   不要把 0x6060、0x60FF、0x6071、0x60FE、0x6077、0x60F4 加入这两组。 */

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
    OFF_6041 = 0,
    OFF_6064 = 2,
    OFF_60B9 = 6,
    OFF_60BA = 8,
    OFF_60BC = 12,
    OFF_603F = 16,
    OFF_60FD = 18
};

struct PdoEntry {
    uint16_t index;
    uint8_t subindex;
    uint8_t bitlen;
};

/* RPDO 0x1600：6040:00 U16 @0，607A:00 I32 @2，60B8:00 U16 @6。 */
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

/* TPDO 0x1A00，ESI/对象字典顺序：6041 @0，6064 @2，60B9 @6，60BA @8，60BC @12，603F @16，60FD @18。 */
inline const PdoEntry* servo_tpdo(int* n)
{
    static const PdoEntry e[] = {
        {0x6041, 0, 16},
        {0x6064, 0, 32},
        {0x60B9, 0, 16},
        {0x60BA, 0, 32},
        {0x60BC, 0, 32},
        {0x603F, 0, 16},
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
   Tx：十进制子索引 1..8 为 INT16 Val（0–20 mA = 0–20000），9..16 为 REAL32 VmACh。
   力传感器读通道 0/1 的 REAL：0x6000:09 / 0x6000:0A。1A00 为固定强制映射，不要改组。 */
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
/* 相对 Tx 起点 Val0（0x6000:01）的字节偏移。 */
inline int ae_vma_offset(int channel) { return 16 + channel * 4; }
/* 相对已登记的 io_vma0（0x6000:09）的字节偏移。循环读取必须用这个：
   pd + io_vma0 + ae_vma_offset_from_vma0(ch)。不要写成 io_vma0 + ae_vma_offset(ch)，
   否则会读到 VmACh4/5（常为 0）。ae_vma_offset(ch) == 16 + ae_vma_offset_from_vma0(ch)。 */
inline int ae_vma_offset_from_vma0(int channel) { return channel * 4; }

/* 通道 0 → 子索引 0x01；通道 1 → 子索引 0x02。REAL：通道 0 为 0x09，通道 1 为 0x0A。 */
inline uint8_t ae_val_subindex(int channel) { return (uint8_t)(channel + 1); }
inline uint8_t ae_vma_subindex(int channel) { return (uint8_t)(channel + 9); }

#endif
