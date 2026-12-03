#include "orvd/vehicle_project/assemble_vehicle_project.h"

#include <type_traits>
#include <utility>

using orvd::system_assembly::SystemRuntimeContext;
using orvd::vehicle_project::AssembledVehicleProject;
static_assert(
    std::is_same_v<decltype(std::declval<const AssembledVehicleProject&>().initial_context()),
                   const SystemRuntimeContext&>);
static_assert(std::is_same_v<decltype(std::declval<AssembledVehicleProject&>().initial_context()),
                             SystemRuntimeContext&>);
