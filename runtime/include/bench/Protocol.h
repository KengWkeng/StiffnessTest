#pragma once
#include <array>
#include <cstdint>
#include <cstring>
#include <type_traits>

namespace bench {
// 本机Linux线协议：显式小端编码，不传C++指针、padding或std::string。
constexpr std::uint32_t wireMagic = 0x32525453;
constexpr std::uint32_t wireVersion = 2;
constexpr std::size_t wireSize = 96;
enum class Op : std::uint32_t {
    Hello = 1,
    Renew,
    Move,
    Stop,
    Reset,
    Query,
    Goodbye,
    Reply = 100,
    Status = 101
};
enum class State : std::uint32_t { Ready, Running, Stopping, Stopped, FaultLatched };
enum class Code : std::uint32_t {
    Ok,
    Invalid,
    Session,
    Sequence,
    Expired,
    Busy,
    QueueFull,
    NoLease,
    Fault,
    LeaseExpired,
    Disconnected,
    InvalidInput,
    Timing,
    ReferenceFinished,
    Stopped
};
struct Message {
    Op op = Op::Query;
    std::uint64_t session = 0, generation = 1, sequence = 0, stampNs = 0, progress = 0;
    // 各操作复用固定字段，字段语义见协议文档。
    std::uint64_t a = 0, b = 0, c = 0, d = 0, e = 0;
};
using Packet = std::array<std::uint8_t, wireSize>;
inline void put32(Packet &p, std::size_t at, std::uint32_t x) noexcept {
    for (unsigned i = 0; i < 4; ++i)
        p[at + i] = std::uint8_t(x >> (8 * i));
}
inline void put64(Packet &p, std::size_t at, std::uint64_t x) noexcept {
    for (unsigned i = 0; i < 8; ++i)
        p[at + i] = std::uint8_t(x >> (8 * i));
}
inline std::uint32_t get32(const Packet &p, std::size_t at) noexcept {
    std::uint32_t x = 0;
    for (unsigned i = 0; i < 4; ++i)
        x |= std::uint32_t(p[at + i]) << (8 * i);
    return x;
}
inline std::uint64_t get64(const Packet &p, std::size_t at) noexcept {
    std::uint64_t x = 0;
    for (unsigned i = 0; i < 8; ++i)
        x |= std::uint64_t(p[at + i]) << (8 * i);
    return x;
}
inline std::uint64_t bits(double x) noexcept {
    std::uint64_t u;
    std::memcpy(&u, &x, 8);
    return u;
}
inline double number(std::uint64_t u) noexcept {
    double x;
    std::memcpy(&x, &u, 8);
    return x;
}
inline Packet encode(const Message &m) noexcept {
    Packet p{};
    put32(p, 0, wireMagic);
    put32(p, 4, wireVersion);
    put32(p, 8, wireSize);
    put32(p, 12, std::uint32_t(m.op));
    const std::uint64_t v[] = {m.session, m.generation, m.sequence, m.stampNs, m.progress,
                               m.a,       m.b,          m.c,        m.d,       m.e};
    for (std::size_t i = 0; i < 10; ++i)
        put64(p, 16 + 8 * i, v[i]);
    return p;
}
inline bool decode(const Packet &p, Message &m) noexcept {
    if (get32(p, 0) != wireMagic || get32(p, 4) != wireVersion || get32(p, 8) != wireSize)
        return false;
    m.op = Op(get32(p, 12));
    m.session = get64(p, 16);
    m.generation = get64(p, 24);
    m.sequence = get64(p, 32);
    m.stampNs = get64(p, 40);
    m.progress = get64(p, 48);
    m.a = get64(p, 56);
    m.b = get64(p, 64);
    m.c = get64(p, 72);
    m.d = get64(p, 80);
    m.e = get64(p, 88);
    return true;
}
} // namespace bench
