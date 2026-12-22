#include "orvd/wheel_rail_contact/eec_fastsim_solver.h"

namespace orvd::wheel_rail_contact {
namespace {

struct EecFastsimWorkspace final : WheelRailContactSolver::Workspace {
    WheelRailContactWorkspace contact;
};

}  // namespace

EecFastsimSolver::EecFastsimSolver(
    const ProfilePoints& wheel_profile, const ProfilePoints& rail_profile,
    const WheelProfilePreprocessingConfiguration& preparation,
    const WheelRailContactConfiguration& configuration)
    : right_(wheel_profile, rail_profile, WheelSide::kRight, preparation,
             configuration),
      left_(wheel_profile, rail_profile, WheelSide::kLeft, preparation,
            configuration) {}

std::unique_ptr<WheelRailContactSolver::Workspace>
EecFastsimSolver::CreateWorkspace() const {
    auto workspace = std::make_unique<EecFastsimWorkspace>();
    // The two sides mirror one profile pair and need the same buffers.
    right_.PrepareWorkspace(workspace->contact);
    return workspace;
}

void EecFastsimSolver::Evaluate(std::span<const WheelContactTask> wheels,
                                Workspace& workspace) const {
    WheelRailContactWorkspace& contact =
        static_cast<EecFastsimWorkspace&>(workspace).contact;
    for (const WheelContactTask& wheel : wheels) {
        const WheelRailContactResult result =
            model(wheel.side).Evaluate(*wheel.input, contact);
        wheel.load->patch_count = result.count;
        for (std::size_t slot = 0; slot < result.count; ++slot) {
            const WheelRailContactPatchResult& patch = result.patches[slot];
            ContactPatchLoad& load = wheel.load->patches[slot];
            load.point_meters = patch.wrench.contact_point_meters;
            load.rail_on_wheel = patch.wrench.rail_on_wheel;
            load.normal_force_newtons = patch.normal.normal_force_newtons;
            load.longitudinal_force_newtons =
                patch.tangential.longitudinal_force_newtons;
            load.lateral_force_newtons = patch.tangential.lateral_force_newtons;
            load.longitudinal_creepage = patch.creepages.longitudinal;
            load.lateral_creepage = patch.creepages.lateral;
            load.contact_frame_angle_radians = patch.contact_frame_angle_radians;
        }
    }
}

double EecFastsimSolver::CalcEffectiveRollingRadius(
    WheelSide side, const WheelRailContactInput& input,
    Workspace& workspace) const {
    const WheelRailContactModel& side_model = model(side);
    const WheelRailContactResult result = side_model.Evaluate(
        input, static_cast<EecFastsimWorkspace&>(workspace).contact);
    if (result.count != 1) {
        return side_model.geometry().configuration().nominal_rolling_radius_meters;
    }
    const Eigen::Vector3d axle = input.wheel.rotation_track_from_profile.col(1);
    const Eigen::Vector3d arm = result.patches[0].wrench.contact_point_meters -
                                input.wheel.origin_track_meters;
    return (arm - arm.dot(axle) * axle).norm();
}

}  // namespace orvd::wheel_rail_contact
