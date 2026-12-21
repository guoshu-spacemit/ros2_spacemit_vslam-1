/**
 * @file test_navigation_command_state.cpp
 * @brief Test controller behavior after odometry or localization loss.
 */
#include <plan_manage/navigation_command_state.h>

#include <cstdlib>
#include <iostream>

namespace
{
void Require(bool condition, const char* message)
{
    if (!condition)
    {
        std::cerr << message << '\n';
        std::exit(1);
    }
}
} // namespace

int main()
{
    using State = scan_planner::NavigationCommandState;
    using Mode = State::Mode;
    State state;
    Require(state.GetMode() == Mode::kWaiting, "startup authorized a route");
    Require(!state.Accept(0, 0, Mode::kGlobalRoute), "unstamped retained path accepted");
    Require(!state.Accept(-1, 0, Mode::kLocalGoal), "negative stamp accepted");
    Require(!state.Accept(1, 1000000000U, Mode::kGlobalRoute), "invalid nanoseconds accepted");

    Require(state.Accept(1, 0, Mode::kGlobalRoute), "initial route rejected");
    Require(state.Accept(1, 2, Mode::kLocalGoal), "fallback goal rejected");
    Require(!state.Accept(1, 1, Mode::kWaiting), "late cancellation erased the fallback");
    Require(!state.Accept(1, 0, Mode::kGlobalRoute), "late old route replaced the fallback");
    Require(!state.Accept(1, 2, Mode::kWaiting), "equal-stamp cancellation erased the fallback");
    Require(state.GetMode() == Mode::kLocalGoal, "rejected commands changed execution mode");

    Require(state.Accept(1, 3, Mode::kWaiting), "new goal could not cancel local execution");
    Require(
        state.Accept(1, 4, Mode::kGlobalRoute), "successful new route could not replace fallback");
    Require(!state.Accept(1, 2, Mode::kLocalGoal), "stale fallback displaced the new route");
    state.SetMode(Mode::kWaiting); // invalid route / measured arrival cancels execution
    Require(!state.Accept(1, 4, Mode::kGlobalRoute), "cancel allowed a retained route to restart");
    Require(state.Accept(2, 0, Mode::kLocalGoal), "next task could not use local fallback");
    Require(state.GetMode() == Mode::kLocalGoal, "final fallback mode missing");
    std::cout << "navigation command ordering: PASS\n";
}
