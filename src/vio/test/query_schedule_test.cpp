// Verify query cadence during tracking, fallback and recovery.
#include <cassert>
#include <chrono>
#include <stdexcept>

#include "vio/query_schedule.h"

using std::chrono::milliseconds;
using std::chrono::seconds;
using vio::QuerySchedule;

int main()
{
    const QuerySchedule::Clock::time_point start{};
    QuerySchedule schedule(milliseconds(200), seconds(1), seconds(10), milliseconds(200));

    // Before the first verified pose the startup interval applies, whatever
    // navigation reports.
    assert(schedule.IsDue(start, false));
    schedule.MarkStarted(start);
    assert(!schedule.IsDue(start + milliseconds(199), true));
    assert(schedule.IsDue(start + milliseconds(200), true));
    assert(!schedule.IsRecovering(start + milliseconds(200), false));

    // A match while navigation is LOCALIZED keeps querying at the reference rate.
    schedule.MarkStarted(start + milliseconds(200));
    schedule.Matched(start + milliseconds(900));
    assert(schedule.HasEverMatched());
    assert(!schedule.IsDue(start + milliseconds(1199), true));
    assert(schedule.IsDue(start + milliseconds(1200), true));
    assert(!schedule.IsRecovering(start + milliseconds(1200), true));

    // Navigation leaving LOCALIZED raises the rate at once.
    assert(schedule.IsDue(start + milliseconds(400), false));
    assert(schedule.IsRecovering(start + milliseconds(400), false));

    // Ten seconds without a match raise the rate while still LOCALIZED.
    schedule.MarkStarted(start + seconds(10));
    assert(!schedule.IsDue(start + seconds(10) + milliseconds(800), true));
    assert(!schedule.IsRecovering(start + seconds(10) + milliseconds(899), true));
    assert(schedule.IsRecovering(start + seconds(10) + milliseconds(900), true));
    schedule.MarkStarted(start + seconds(11));
    assert(schedule.IsDue(start + seconds(11) + milliseconds(200), true));

    // The next match returns to the reference rate.
    schedule.Matched(start + seconds(12));
    schedule.MarkStarted(start + seconds(12));
    assert(!schedule.IsDue(start + seconds(12) + milliseconds(999), true));
    assert(schedule.IsDue(start + seconds(13), true));

    // Equal reference and recovery intervals never report a recovery rate.
    QuerySchedule constant(milliseconds(200), seconds(1), seconds(10), seconds(1));
    constant.Matched(start);
    assert(!constant.IsRecovering(start + seconds(60), false));

    bool rejected = false;
    try
    {
        QuerySchedule invalid(milliseconds(200), milliseconds(200), seconds(10), seconds(1));
    }
    catch (const std::invalid_argument&)
    {
        rejected = true;
    }
    assert(rejected);
    return 0;
}
