#include "orvd/wheel_rail_contact/wheel_rail_contact_solver.h"

#include <type_traits>

static_assert(std::is_aggregate_v<
              orvd::wheel_rail_contact::WheelRailContactInput>);
static_assert(std::is_aggregate_v<orvd::wheel_rail_contact::WheelContactLoad>);
static_assert(std::is_abstract_v<
              orvd::wheel_rail_contact::WheelRailContactSolver>);
