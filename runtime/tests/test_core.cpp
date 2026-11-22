#include "bench/Devices.h"
#include "bench/ForceControl.h"
#include "bench/Runtime.h"
#include <atomic>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <thread>

namespace {
int checks = 0;
void check(bool x, int line) {
    ++checks;
    if (!x) {
        std::cerr << "failed line " << line << '\n';
        std::exit(1);
    }
}
} // namespace
#define CHECK(x) check((x), __LINE__)
int main() {
    using namespace bench;
    {
        SpscQueue<std::uint64_t, 2> q;
        std::uint64_t x = 0;
        CHECK(q.producerFree() == 2);
        CHECK(q.push(1));
        CHECK(q.push(2));
        CHECK(!q.push(3));
        CHECK(q.pop(x) && x == 1);
        CHECK(q.push(3));
        CHECK(q.pop(x) && x == 2);
        CHECK(q.pop(x) && x == 3);
        CHECK(!q.pop(x));
    }
    {
        SpscQueue<std::uint64_t, 64> q;
        std::atomic<bool> failed{false};
        constexpr std::uint64_t count = 300000;
        std::thread producer([&] {
            for (std::uint64_t i = 1; i <= count; ++i)
                while (!q.push(i))
                    std::this_thread::yield();
        });
        std::thread consumer([&] {
            for (std::uint64_t i = 1; i <= count; ++i) {
                std::uint64_t x;
                while (!q.pop(x))
                    std::this_thread::yield();
                if (x != i)
                    failed = true;
            }
        });
        producer.join();
        consumer.join();
        CHECK(!failed.load());
        CHECK(q.producerFree() == 64);
    }
    {
        Message m;
        m.op = Op::Move;
        m.session = 123;
        m.generation = 99;
        m.sequence = 25;
        m.a = bits(-0.004);
        auto p = encode(m);
        Message decoded;
        CHECK(decode(p, decoded));
        CHECK(decoded.session == 123 && decoded.sequence == 25);
        CHECK(number(decoded.a) == -0.004);
        p[4] = 0;
        CHECK(!decode(p, decoded));
    }
    {
        RuntimeSafetyManager s;
        CHECK(!s.canMove(1));
        s.renew(100);
        CHECK(s.canMove(2));
        s.started();
        s.tick(100, true);
        CHECK(s.state() == State::Stopping);
        s.stop(Code::Stopped);
        CHECK(s.reason() == Code::LeaseExpired);
        s.stopped();
        CHECK(s.state() == State::FaultLatched);
        CHECK(!s.reset(101, true));
        s.renew(200);
        CHECK(!s.reset(150, false));
        CHECK(s.reset(150, true));
        s.revoke();
        CHECK(!s.canMove(150));
    }
    {
        DeviceIdentity id{};
        Cia402ServoDevice motor(id);
        std::uint8_t frame[8] = {0x27, 0, 0xff, 0xff, 0xff, 0xff, 0, 0};
        CHECK(motor.decodeInputs(frame, 6, 1, 1));
        CHECK(motor.position() == -1);
        CHECK(motor.status() == 0x27);
        CHECK(!motor.decodeInputs(frame, 5, 2, 2));
        CHECK(!motor.healthy());
        AnalogInputDevice ai(id);
        CHECK(ai.decodeInputs(frame, 8, 4, 10));
        CHECK(ai.samples()[1].cycle == 4);
        CHECK(!ai.decodeInputs(frame, 7, 5, 11));
        CHECK(!ai.healthy());
    }
    {
        UnavailableForceLaw law;
        motion::InitialCommandState initial{};
        motion::VelocityIntent out{};
        CHECK(!law.activate(initial).isOk());
        CHECK(!law.step({}, {}, out).isOk());
        CHECK(!law.isActive());
    }
    {
        Settings settings;
        Shared shared;
        shared.generation.store(1);
        Runtime r(settings, shared, 17);
        std::uint64_t now = 1000000000ULL;
        CHECK(shared.renewals.push({1, now + settings.leaseNs}));
        r.cycle(now);
        CHECK(r.snapshot().generation == 1);
        motion::PlanRequest p;
        p.start.q.v = 0;
        p.end.q.v = 0.005;
        p.kind = settings.planner;
        p.limits = settings.limits;
        auto plan = motion::prepareTrajectory(p);
        CHECK(plan.result.isOk());
        Command c;
        c.message.op = Op::Move;
        c.message.session = 17;
        c.message.generation = 1;
        c.message.sequence = 1;
        c.message.stampNs = now;
        c.segment = plan.segment;
        CHECK(shared.commands.push(c));
        now += settings.periodNs;
        r.cycle(now);
        CHECK(r.snapshot().state == State::Running);
        for (unsigned i = 0; i < 100; ++i) {
            now += settings.periodNs;
            r.cycle(now);
            Snapshot s;
            while (shared.snapshots.pop(s)) {
            }
        }
        CHECK(r.snapshot().position > 0);
        CHECK(r.snapshot().velocity > 0);
        // 停止必须取消同批已排队、但尚未准入的旧轨迹。
        c.message.sequence = 3;
        c.message.stampNs = now;
        CHECK(shared.commands.push(c));
        shared.stop.request.store(std::uint64_t(Code::Stopped));
        for (unsigned i = 0; i < 400; ++i) {
            now += settings.periodNs;
            r.cycle(now);
            Snapshot s;
            while (shared.snapshots.pop(s)) {
            }
        }
        Message result;
        bool staleRejected = false;
        while (shared.receipts.pop(result))
            if (result.sequence == 3 && result.a == std::uint64_t(Code::Expired))
                staleRejected = true;
        CHECK(staleRejected);
        CHECK(shared.cancellationEpoch.load() > 0);
        CHECK(r.snapshot().state == State::Stopped || r.snapshot().state == State::FaultLatched);
        CHECK(r.snapshot().velocity == 0);
        CHECK(!r.snapshot().hardwareFeedbackValid);
    }
    {
        Settings settings;
        Shared shared;
        Runtime r(settings, shared, 1);
        shared.generation = 1;
        std::uint64_t now = 1000000000;
        shared.renewals.push({1, now + settings.leaseNs});
        r.cycle(now);
        Command c;
        c.message.op = Op::Reset;
        c.message.session = 1;
        c.message.generation = 1;
        c.message.stampNs = now;
        c.message.sequence = 2;
        shared.commands.push(c);
        r.cycle(now + 1);
        shared.generation = 2;
        r.cycle(now + 2);
        CHECK(r.snapshot().state == State::FaultLatched);
    }
    std::cout << checks << " core checks, SPSC 300000 ordered transfers passed\n";
}
