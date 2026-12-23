#pragma once

#include <memory>
#include <span>

#include "orvd/wheel_rail_contact/wheel_rail_contact_model.h"
#include "orvd/wheel_rail_contact/wheel_rail_contact_solver.h"

// ORVD's own contact theory as a solver: the EEC normal force and FASTSIM, on
// the two side models of one wheel profile against one rail profile.

namespace orvd::wheel_rail_contact {

class EecFastsimSolver final : public WheelRailContactSolver {
  public:
    // Throws as WheelRailContactModel does.
    EecFastsimSolver(const ProfilePoints& wheel_profile,
                     const ProfilePoints& rail_profile,
                     const WheelProfilePreprocessingConfiguration& preparation,
                     const WheelRailContactConfiguration& configuration);

    [[nodiscard]] const WheelRailContactModel& model(WheelSide side) const & {
        return side == WheelSide::kRight ? right_ : left_;
    }
    [[nodiscard]] const WheelRailContactModel& model(WheelSide side) const && =
        delete;

    [[nodiscard]] bool TakesAllWheelsAtOnce() const override { return false; }
    // Sized in full: a later call allocates nothing.
    [[nodiscard]] std::unique_ptr<Workspace> CreateWorkspace() const override;
    void Evaluate(std::span<const WheelContactTask> wheels,
                  Workspace& workspace) const override;
    // For a single loaded patch, the distance from the axle to the rail
    // material reference point. With no loaded patch or more than one, the
    // nominal rolling radius of the wheel profile.
    [[nodiscard]] double CalcEffectiveRollingRadius(
        WheelSide side, const WheelRailContactInput& input,
        Workspace& workspace) const override;

  private:
    WheelRailContactModel right_;
    WheelRailContactModel left_;
};

}  // namespace orvd::wheel_rail_contact
