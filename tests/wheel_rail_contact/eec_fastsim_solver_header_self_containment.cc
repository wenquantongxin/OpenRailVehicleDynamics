#include "orvd/wheel_rail_contact/eec_fastsim_solver.h"

#include <type_traits>
#include <utility>

template <typename Solver>
concept BorrowsModelFromRvalue = requires(Solver&& solver) {
    std::forward<Solver>(solver).model(
        orvd::wheel_rail_contact::WheelSide::kRight);
};

static_assert(std::is_base_of_v<
              orvd::wheel_rail_contact::WheelRailContactSolver,
              orvd::wheel_rail_contact::EecFastsimSolver>);
static_assert(!BorrowsModelFromRvalue<
              const orvd::wheel_rail_contact::EecFastsimSolver>);
