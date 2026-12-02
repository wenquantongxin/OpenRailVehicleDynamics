#include "vehicle_project_preview_computation.h"

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <memory>
#include <optional>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "orvd/configuration/initial_positions.h"
#include "orvd/configuration/vehicle_contact_record.h"
#include "orvd/multibody_model/multibody_evaluation_context.h"
#include "orvd/multibody_model/multibody_rigid_pose.h"
#include "orvd/vehicle_project/vehicle_project_initial_state.h"
#include "orvd/wheel_rail_contact/profile_points.h"

namespace orvd::vehicle_project_editing::internal {
using vehicle_project::ElementKind;

VehicleProjectPreview ComputeVehicleProjectPreview(
    const vehicle_project::ProjectInitialState& initial_state,
    const configuration::VehicleDefinition& vehicle,
    const configuration::VehicleContactRecord* contact,
    const multibody_model::MultibodyModel& model, const std::optional<PreviewTrack>& track,
    std::uint64_t project_revision) {
    VehicleProjectPreview preview{.project_revision = project_revision};
    auto initial = vehicle_project::ExtractInitialPositions(initial_state);
    if (track) {
        const auto& line = track->line;
        preview.layout_frame = line.EvaluateTrackFrame(track->zero.station_meters).pose();
        const double start = line.start_track_station_meters();
        const double end = line.end_track_station_meters();
        constexpr int overview_intervals = 512;
        std::vector<double> stations;
        stations.reserve(overview_intervals + 1 + initial.free_bodies.size());
        for (int i = 0; i <= overview_intervals; ++i) {
            stations.push_back(std::lerp(start, end, static_cast<double>(i) / overview_intervals));
        }
        // Include the actual stations under the vehicle, also along either tangent extension.
        for (auto& body : initial.free_bodies) {
            auto located = track->zero.Locate(std::move(body));
            stations.push_back(located.station_meters);
            body = located.PlaceOn(line).world_pose;
        }
        std::ranges::sort(stations);
        stations.erase(std::ranges::unique(stations).begin(), stations.end());
        for (double station : stations) {
            preview.track_centerline_meters.push_back(
                line.CenterlinePositionInInertialMeters(station));
        }
    }
    const auto context = model.CreateDefaultContext();
    Eigen::VectorXd positions = Eigen::VectorXd::Zero(model.num_generalized_positions());
    configuration::CalcInitialGeneralizedPositions(model, initial, positions);
    model.SetGeneralizedPositions(context.get(), positions);

    const auto pose_of_frame = [&](const std::string& frame_name) {
        return model.CalcPoseInWorld(*context, model.GetFrameByName(frame_name));
    };

    for (const configuration::VehicleRigidBodyDefinition& body : vehicle.rigid_bodies) {
        const multibody_model::RigidPose pose =
            model.CalcPoseInWorld(*context, model.GetRigidBodyByName(body.name));
        preview.rigid_bodies.push_back({body.name, pose.rotation(), pose.translation()});
    }
    for (const configuration::VehicleFixedFrameDefinition& frame : vehicle.fixed_frames) {
        const multibody_model::RigidPose pose = pose_of_frame(frame.name);
        preview.fixed_frames.push_back({frame.name, pose.rotation(), pose.translation()});
    }

    // A joint keeps the origins of its two frames together.
    for (const configuration::VehicleRevoluteJointDefinition& joint : vehicle.revolute_joints) {
        const multibody_model::RigidPose parent_frame = pose_of_frame(joint.parent_frame_name);
        preview.revolute_joints.push_back(
            {joint.name, parent_frame.translation(),
             parent_frame.rotation() * joint.axis_in_parent_frame.normalized()});
    }
    const auto draw_joint_locations = [&](const auto& joints,
                                          std::vector<JointLocationDrawing>& drawings) {
        for (const auto& joint : joints) {
            drawings.push_back({joint.name, pose_of_frame(joint.parent_frame_name).translation()});
        }
    };
    draw_joint_locations(vehicle.ball_rpy_joints, preview.ball_rpy_joints);
    draw_joint_locations(vehicle.weld_joints, preview.weld_joints);

    const auto draw_force_elements = [&](ElementKind kind, const auto& elements) {
        for (const auto& element : elements) {
            preview.force_elements.push_back(
                {{kind, element.name},
                 pose_of_frame(element.reference_frame_name).translation(),
                 pose_of_frame(element.opposite_frame_name).translation()});
        }
    };
    draw_force_elements(ElementKind::kTranslationalSpringDamper,
                        vehicle.translational_spring_dampers);
    draw_force_elements(ElementKind::kRollSpringDamperCouple, vehicle.roll_spring_damper_couples);
    draw_force_elements(ElementKind::kSeriesSpringViscousDamper,
                        vehicle.series_spring_viscous_dampers);
    draw_force_elements(ElementKind::kPointToPointSeriesSpringBilinearDamper,
                        vehicle.point_to_point_series_spring_bilinear_dampers);
    draw_force_elements(ElementKind::kSaturatedPiecewiseLinearDamper,
                        vehicle.saturated_piecewise_linear_dampers);
    draw_force_elements(ElementKind::kReferenceFrameLinearBushing,
                        vehicle.reference_frame_linear_bushings);
    draw_force_elements(ElementKind::kPointToPointLinearSpringDamper,
                        vehicle.point_to_point_linear_spring_dampers);
    draw_force_elements(ElementKind::kPointToPointHystereticSpring,
                        vehicle.point_to_point_hysteretic_springs);

    // One wheel per contact interface, in the declaration's interface order,
    // as vehicle_project_preview.h states. The carrier-frame components R_BW
    // gives are the wheel body's own for the reason scene_observation's
    // scene_topology.h gives for SceneWheelPlacement; the contact declaration
    // check that reason needs has passed, as this function requires.
    if (contact) {
        std::unordered_map<std::string, Eigen::Matrix3d> rotation_body_from_profile_of_carrier;
        for (const configuration::VehicleContactCarrierDeclaration& carrier :
             contact->declaration.carriers) {
            rotation_body_from_profile_of_carrier.emplace(
                carrier.carrier_name, carrier.rotation_body_from_nonspinning_wheel_profile);
        }
        const double datum_magnitude_meters = contact->wheel.wheel_lateral_datum_magnitude_meters;
        for (const configuration::VehicleContactInterfaceDeclaration& interface :
             contact->declaration.interfaces) {
            // +magnitude for the right wheel, -magnitude for the left: the
            // sign MakePoseConstants gives the lateral datum in configuration's
            // wheel-rail contact assembly.
            const double signed_lateral_datum_meters =
                interface.side == wheel_rail_contact::WheelSide::kRight ? datum_magnitude_meters
                                                                        : -datum_magnitude_meters;
            const multibody_model::RigidPose wheel_body = model.CalcPoseInWorld(
                *context, model.GetRigidBodyByName(interface.wheel_body_name));
            const Eigen::Matrix3d rotation_drawing_from_profile =
                wheel_body.rotation() *
                rotation_body_from_profile_of_carrier.at(interface.carrier_name);
            preview.wheels.push_back(
                {interface.interface_name, interface.wheel_body_name,
                 wheel_body.translation() +
                     rotation_drawing_from_profile *
                         Eigen::Vector3d(0.0, signed_lateral_datum_meters, 0.0),
                 rotation_drawing_from_profile *
                     Eigen::Vector3d(0.0, std::copysign(1.0, signed_lateral_datum_meters), 0.0),
                 contact->wheel.nominal_rolling_radius_meters});
        }
    }
    return preview;
}

}  // namespace orvd::vehicle_project_editing::internal
