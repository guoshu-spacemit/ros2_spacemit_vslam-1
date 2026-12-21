// Check frame and input requirements for saved-map navigation.
#include <cassert>
#include <chrono>
#include <limits>
#include <vector>

#include "navigation_bridge/localized_map_contract.h"

using navigation_bridge::LocalizedMapGate;
using navigation_bridge::ValidateMapTransform;

bool IsInvalid(const std::vector<double>& matrix)
{
    try
    {
        ValidateMapTransform(matrix);
        return false;
    }
    catch (const std::invalid_argument&)
    {
        return true;
    }
}

int main()
{
    const std::vector<double> rigid{0, -1, 0, 12, 1, 0, 0, -3, 0, 0, 1, 5, 0, 0, 0, 1};
    ValidateMapTransform(rigid);
    auto bad = rigid;
    bad[0] = 0.25;
    assert(IsInvalid(bad));
    bad = rigid;
    bad[15] = 0;
    assert(IsInvalid(bad));
    bad = rigid;
    bad[10] = -1;
    assert(IsInvalid(bad));
    bad = rigid;
    bad[3] = std::numeric_limits<double>::infinity();
    assert(IsInvalid(bad));
    assert(IsInvalid({}));

    LocalizedMapGate gate;
    const auto received = LocalizedMapGate::Clock::now();
    const auto limit = std::chrono::milliseconds(500);
    assert(!gate.Admit(1, "map", "map"));
    gate.GetStatus("LOCALIZING: native request pending");
    assert(!gate.Admit(1, "map", "map"));
    gate.GetStatus("LOCALIZED: native callback success timestamp_ns=1");
    const auto generation = gate.Generation();
    assert(!gate.Admit(0, "map", "map"));
    assert(!gate.Admit(1, "slam_world", "map"));
    assert(gate.Admit(1, "map", "map"));
    assert(!gate.Admit(1, "map", "map"));
    assert(gate.Admit(2, "map", "map"));
    assert(!gate.Admit(1, "map", "map"));
    assert(gate.Current(generation, received, received + limit, limit));
    assert(!gate.Current(
        generation, received, received + limit + std::chrono::milliseconds(1), limit));
    gate.GetStatus("LOCALIZED still tracking");
    assert(gate.Generation() == generation);
    gate.GetStatus("WAITING: fresh session");
    assert(!gate.Current(generation, received, received, limit));
    gate.GetStatus("LOCALIZED: fresh native map accepted");
    assert(!gate.Current(generation, received, received, limit));
    assert(gate.Admit(1, "map", "map"));
    gate.GetStatus("FAILED: native refinement rejected");
    assert(!gate.Admit(2, "map", "map"));
    gate.GetStatus("LOCALIZED_BUT_INVALID");
    assert(!gate.IsLocalized());
}
