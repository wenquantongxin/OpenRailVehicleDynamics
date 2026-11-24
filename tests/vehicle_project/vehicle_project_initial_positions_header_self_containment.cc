#include "orvd/vehicle_project/vehicle_project_initial_positions.h"

#include <type_traits>
#include <utility>

static_assert(std::is_same_v<decltype(orvd::vehicle_project::ImportInitialPositions(
                                 std::declval<orvd::vehicle_project::VehicleProject&>(),
                                 std::declval<const orvd::configuration::ResolvedStartupState&>())),
                             void>);
