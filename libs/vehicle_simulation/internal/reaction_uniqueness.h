#pragma once

#include <array>
#include <vector>

#include "orvd/system_assembly/compiled_system_plan.h"

namespace orvd::vehicle_simulation::internal {

struct ReactionUniqueness {
    // In report order: tree joints, then spatial constraints. Force xyz, then torque xyz.
    std::vector<std::array<bool, 6>> spatial;
    // Couplings and their terms in declaration order, before splitting by unit.
    std::vector<bool> terms;
};

// At a closed sample of a constrained system. A component counts as unique if it occupies
// at most one millionth of every self-equilibrated load. Compare forces with torques
// divided by 10 m, and torques with forces multiplied by 0.1 m.
[[nodiscard]] ReactionUniqueness JudgeReactions(const system_assembly::SystemInstance& system,
                                                const system_assembly::CompiledSystemPlan& plan,
                                                system_assembly::SystemRuntimeContext& context);

}  // namespace orvd::vehicle_simulation::internal
