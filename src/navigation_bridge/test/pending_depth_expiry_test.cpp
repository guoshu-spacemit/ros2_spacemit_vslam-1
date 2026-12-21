// Verify that stale depth buffers are released without a new frame.
#include <cassert>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <future>
#include <map>
#include <memory>
#include <mutex>
#include <thread>

#include "navigation_bridge/pending_depth_expiry.h"

using navigation_bridge::ExpirePendingDepths;
using navigation_bridge::PendingDepthClock;
using navigation_bridge::WaitForPairAndExpireDepths;
using std::chrono_literals::operator""s;
using std::chrono_literals::operator""ms;

struct Import
{
    explicit Import(std::shared_ptr<std::promise<void>> released) : released(std::move(released)) {}

    ~Import() { released->set_value(); }

    std::shared_ptr<std::promise<void>> released;
};

struct Pending
{
    std::shared_ptr<Import> imported;
    PendingDepthClock::time_point received;
};

using DepthMap = std::map<std::int64_t, Pending>;

// Runs the same deadline-wait implementation as the node. The tracked import
// stands in for ImportedBuffer: erasing the final shared_ptr signals release.
class Waiter
{
public:
    explicit Waiter(PendingDepthClock::duration maximum_age,
        PendingDepthClock::time_point next_publish = PendingDepthClock::time_point{})
    {
        worker_ = std::thread(
            [this, maximum_age, next_publish]()
            {
                std::unique_lock<std::mutex> lock(mutex);
                started_.set_value();
                WaitForPairAndExpireDepths(
                    lock, changed, depths, maximum_age, next_publish,
                    [this]() { return stopping_; }, [this]() { return pair_generation_ != 0; });
                published.set_value(pair_generation_);
            });
        started_.get_future().get();
    }

    ~Waiter()
    {
        {
            std::lock_guard<std::mutex> lock(mutex);
            stopping_ = true;
        }
        changed.notify_one();
        worker_.join();
    }

    std::future<void> Depth(std::int64_t stamp)
    {
        auto released = std::make_shared<std::promise<void>>();
        auto result = released->get_future();
        {
            std::lock_guard<std::mutex> lock(mutex);
            depths[stamp] = {std::make_shared<Import>(released), PendingDepthClock::now()};
        }
        changed.notify_one();
        return result;
    }

    // A pose notification or spurious wakeup must not extend any depth's age.
    void PoseNotification() { changed.notify_one(); }

    void Pair(unsigned generation)
    {
        {
            std::lock_guard<std::mutex> lock(mutex);
            pair_generation_ = generation;
        }
        changed.notify_one();
    }

    DepthMap depths;
    std::mutex mutex;
    std::condition_variable changed;
    std::promise<unsigned> published;

private:
    std::promise<void> started_;
    bool stopping_{false};
    unsigned pair_generation_{0};
    std::thread worker_;
};

void ReceiptBoundaryAndMatching()
{
    const PendingDepthClock::time_point received(10s);
    DepthMap depths;
    auto released = std::make_shared<std::promise<void>>();
    auto release = released->get_future();
    depths.emplace(123, Pending{std::make_shared<Import>(released), received});

    const auto deadline = ExpirePendingDepths(depths, received + 500ms, 500ms);
    assert(depths.size() == 1);
    assert(deadline == received + 500ms + PendingDepthClock::duration{1});
    assert(release.wait_for(0ms) == std::future_status::timeout);

    // At the inclusive boundary, the exact-stamp match can take ownership.
    assert(depths.find(124) == depths.end());
    auto paired = std::move(depths.at(123));
    depths.erase(123);
    assert(!ExpirePendingDepths(depths, received + 1s, 500ms));
    assert(release.wait_for(0ms) == std::future_status::timeout);
    paired.imported.reset();
    assert(release.wait_for(0ms) == std::future_status::ready);

    // A pose arriving one steady-clock tick too late cannot recover the import.
    auto late_release = std::make_shared<std::promise<void>>();
    auto late = late_release->get_future();
    depths.emplace(456, Pending{std::make_shared<Import>(late_release), received});
    assert(!ExpirePendingDepths(depths, received + 500ms + PendingDepthClock::duration{1}, 500ms));
    assert(depths.find(456) == depths.end());
    assert(late.wait_for(0ms) == std::future_status::ready);
}

void CapacityAndOutOfOrderReceipts()
{
    const PendingDepthClock::time_point now(20s);
    DepthMap depths;
    // Preserve all sixteen young entries at the existing configured capacity.
    for (std::int64_t stamp = 0; stamp < 16; ++stamp)
        depths.emplace(stamp, Pending{nullptr, now});
    assert(ExpirePendingDepths(depths, now + 500ms, 500ms));
    assert(depths.size() == 16);

    // Receipt order need not follow source timestamp order.
    depths.at(14).received = now - 501ms;
    depths.at(3).received = now - 200ms;
    const auto next = ExpirePendingDepths(depths, now, 500ms);
    assert(depths.size() == 15);
    assert(depths.count(14) == 0);
    assert(depths.count(0) == 1);
    assert(next == now + 300ms + PendingDepthClock::duration{1});
}

int main()
{
    ReceiptBoundaryAndMatching();
    CapacityAndOutOfOrderReceipts();

    {
        // The worker begins idle. One unmatched depth arms its first deadline;
        // no later depth, pose, stop notification or polling releases it.
        Waiter waiter(30ms);
        auto released = waiter.Depth(13303);
        assert(released.wait_for(2s) == std::future_status::ready);
        std::lock_guard<std::mutex> lock(waiter.mutex);
        assert(waiter.depths.empty());
    }
    {
        Waiter waiter(30ms);
        auto released = waiter.Depth(13305);
        for (unsigned index = 0; index < 400 && released.wait_for(5ms) != std::future_status::ready;
            ++index)
            waiter.PoseNotification();
        assert(released.wait_for(0ms) == std::future_status::ready);
    }
    {
        // Import expiry must also run while a paired cloud is rate limited.
        Waiter waiter(30ms, PendingDepthClock::now() + 200ms);
        auto published = waiter.published.get_future();
        auto released = waiter.Depth(13303);
        waiter.Pair(1);
        assert(released.wait_for(2s) == std::future_status::ready);
        assert(published.wait_for(0ms) == std::future_status::timeout);
        waiter.Pair(2);
        assert(published.wait_for(2s) == std::future_status::ready);
        assert(published.get() == 2);
    }
    {
        // Stop wakes an idle worker that has neither input nor a deadline.
        Waiter waiter(500ms);
    }
}
