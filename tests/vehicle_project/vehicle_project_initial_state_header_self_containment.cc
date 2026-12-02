#include <type_traits>
#include <utility>

#include "orvd/vehicle_project/vehicle_project_initial_state.h"

static_assert(std::is_same_v<decltype(orvd::vehicle_project::ImportInitialState(
                                 std::declval<orvd::vehicle_project::VehicleProject&>(),
                                 std::declval<const orvd::configuration::ResolvedStartupState&>())),
                             void>);
