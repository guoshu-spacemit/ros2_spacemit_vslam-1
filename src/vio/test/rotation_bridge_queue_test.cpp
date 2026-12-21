// Standalone C++17 regression: no ROS, DMA buffers or wall clock required.
#include "vio/rotation_bridge_queue.h"
#include <iostream>
#include <stdexcept>

namespace
{
struct Pair
{
    static inline int live = 0;
    int id;

    explicit Pair(int value) : id(value) { ++live; }

    ~Pair() { --live; }

    Pair(const Pair&) = delete;
    Pair& operator=(const Pair&) = delete;
};

using Q = vio::RotationBridgeQueue<Pair>;
using std::chrono_literals::operator""s;

void Check(bool condition, const char* name)
{
    if (!condition)
        throw std::runtime_error(name);
}

Q::Clock::time_point At(int us)
{
    return Q::Clock::time_point{} + 1s + std::chrono::microseconds(us);
}

Q::Entry Frame(int id, double degrees, int us, unsigned epoch = 1)
{
    return {std::make_unique<Pair>(id), 33216000LL * id, At(us),
        Q::Motion{epoch, degrees * 0.017453292519943295}};
}

void Chain(int dispatch, int lead, double turn, unsigned epoch)
{
    Q q(true);
    q.Push(Frame(1328, 0, -64000));
    Check(q.Take(At(-63900)).selected.pair->id == 1328, "anchor");
    q.Push(Frame(1329, 11.07, -lead - 351));
    q.Push(Frame(1330, 24.077, -lead));
    auto a = q.Take(At(0));
    Check(a.bridge && a.selected.pair->id == 1329, "first bridge");
    auto old = q.Push(Frame(1331, 11.07 + turn, 33589, epoch));
    auto b = q.Take(At(dispatch));
    const bool eligible = dispatch <= 40000 && dispatch + lead <= 50000 && turn >= 25 && epoch == 1;
    Check(b.bridge == eligible, "second bridge budget");
    if (eligible)
    {
        Check(b.selected.pair->id == 1330 && q.IsReady(), "second bridge");
        q.Push(Frame(1332, 52, 66000));
        auto c = q.Take(At(67500));
        Check(!c.bridge && c.selected.pair->id == 1332 && c.retired.pair &&
                c.retired.pair->id == 1331,
            "third bridge forbidden");
    }
    else
    {
        Check(b.selected.pair->id == 1331, "latest after refusal");
        Check(bool(old.pair) != bool(b.retired.pair), "retire once");
        Check((old.pair ? old.pair : b.retired.pair)->id == 1330, "retired id");
    }
    Check(!q.IsReady(), "drain");
}

void History()
{
    Q::MotionHistory h;
    h.Append(0, 10, 0, 0);
    Check(!h.At(5000000), "no extrapolation");
    h.Append(10000000, 10, 0, 0);
    const auto a = h.At(5000000);
    Check(a && std::abs(a->radians - 0.05) < 1e-10, "integral");
    h.Append(20000001, 10, 0, 0);
    Check(!h.At(10000000) && h.At(20000001)->epoch != a->epoch, "gap");
    h.Reset();
    Check(!h.At(20000001), "history reset");
}

void Lifetime()
{
    for (bool enabled : {false, true})
    {
        Q q(enabled);
        q.Push(Frame(1, 0, 0));
        q.Take(At(1));
        q.Push(Frame(2, 13, 100));
        q.Push(Frame(3, 27, 200));
        Check(q.Size() == (enabled ? 2u : 1u), "capacity");
        Check(q.Push(Frame(2, 13, 250)).pair->id == 2, "stale");
        Check(q.Take(At(190101)).selected.pair->id == 3, "expiry");
        q.Push(Frame(4, 40, 200000));
        q.Push(Frame(5, 52, 210000));
        q.Reset();
        Check(!q.IsReady() && Pair::live == 0, "release on reset");
    }
}
}  // namespace

int main()
{
    History();
    Lifetime();
    for (int dt : {33785, 40000, 40001})
        for (int lead : {199, 10000, 10001, 17000})
            for (double turn : {24.99, 27.69})
                for (unsigned epoch : {1u, 2u})
                {
                    Chain(dt, lead, turn, epoch);
                    Check(Pair::live == 0, "leak");
                }
    std::cout << "PASS: motion history, lifetime, 48 scheduling cases\n";
}
