#include "vehicle_project_preview_computation.h"

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <concepts>
#include <memory>
#include <numeric>
#include <optional>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "orvd/configuration/mechanical_assembly_input.h"
#include "orvd/configuration/vehicle_contact_record.h"
#include "orvd/multibody_model/multibody_evaluation_context.h"
#include "orvd/multibody_model/multibody_rigid_pose.h"
#include "orvd/vehicle_project/vehicle_project_element_kind_records.h"
#include "orvd/wheel_rail_contact/profile_points.h"

namespace orvd::vehicle_project_editing::internal {
using vehicle_project::ElementKind;

VehicleProjectPreview ComputeVehicleProjectPreview(
    const Eigen::VectorXd& positions, std::optional<std::array<double, 2>> track_station_range,
    const configuration::MechanicalAssemblyInput& input,
    const configuration::VehicleWheelContactConfiguration* wheel,
    const multibody_model::MultibodyModel& model, const std::optional<PreviewTrack>& track,
    std::uint64_t project_revision) {
    VehicleProjectPreview preview{.project_revision = project_revision};
    if (track) {
        const auto& line = track->line;
        const double start = line.start_track_station_meters();
        const auto [first_body, last_body] = std::ranges::minmax_element(
            track->body_placements, {}, &configuration::ResolvedBodyPlacement::track_station_meters);
        const double grid_station = first_body == track->body_placements.end()
                                        ? start
                                        : std::midpoint(first_body->track_station_meters,
                                                        last_body->track_station_meters);
        preview.grid_frame = line.EvaluateTrackFrame(grid_station).pose();
        const double end = line.end_track_station_meters();
        const auto [first, last] = *track_station_range;
        DrawProjectTrack(*track, first, last, preview);
        preview.path_extension_lengths_meters = {
            (start - first) * line.CenterlineDerivativeInInertialMetersPerMeter(start).norm(),
            (last - end) * line.CenterlineDerivativeInInertialMetersPerMeter(end).norm()};
    }
    const auto context = model.CreateDefaultContext();
    model.SetGeneralizedPositions(context.get(), positions);

    const auto pose_of_frame = [&](const std::string& address) {
        const auto frame = model.GetFrameByName(configuration::SolverObjectName(address));
        return model.CalcPoseInWorld(*context, frame);
    };
    const auto pose_of_body = [&](const std::string& address) {
        const auto body = model.GetRigidBodyByName(configuration::SolverObjectName(address));
        return model.CalcPoseInWorld(*context, body);
    };

    const auto draw_mechanics = [&](const configuration::VehicleDefinition& vehicle) {
        for (const configuration::VehicleRigidBodyDefinition& body : vehicle.rigid_bodies) {
            const multibody_model::RigidPose pose = pose_of_body(body.name);
            preview.rigid_bodies.push_back(
                {body.name, pose.rotation(), pose.translation(),
                 pose.translation() + pose.rotation() * body.center_of_mass_in_body_frame_meters});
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
                if constexpr (requires { element.joint_name; }) {
                    const auto joint = std::ranges::find(
                        preview.revolute_joints, element.joint_name,
                        &RevoluteJointDrawing::joint_name);
                    const auto& point = joint->location_in_drawing_frame_meters;
                    preview.force_elements.push_back({{kind, element.name}, point, point});
                } else {
                    const auto reference = pose_of_frame(element.reference_frame_name);
                    const Eigen::Vector3d point =
                        pose_of_frame(element.opposite_frame_name).translation();
                    Eigen::Vector3d start = reference.translation();
                    if (kind == ElementKind::kPrescribedForce) {
                        // The reference reaction and its moment balance the load at this point.
                        start = point;
                    } else if (kind == ElementKind::kPointPlaneContact) {
                        const Eigen::Vector3d normal = reference.rotation().col(2);
                        start = point - normal.dot(point - start) * normal;
                    }
                    preview.force_elements.push_back({{kind, element.name}, start, point});
                }
            }
        };
        for (const auto kind : vehicle_project::kForceElementKinds) {
            vehicle_project::VisitElementKind(kind, [&]<class Kind>(Kind) {
                if constexpr (requires { Kind::kForceElements; }) {
                    draw_force_elements(kind, vehicle.force_elements.*Kind::kForceElements);
                }
            });
        }
        // Mark coincident origins or draw the link between separated origins.
        VisitConstraintsInOrder(vehicle, [&]<typename Record>(const Record& constraint) {
            using Coupling = configuration::VehicleCoordinateCouplingDefinition;
            if constexpr (!std::same_as<Record, Coupling>) {
                preview.force_elements.push_back(
                    {{vehicle_project::ConstraintKind(constraint), constraint.name},
                     pose_of_frame(constraint.first_frame_name).translation(),
                     pose_of_frame(constraint.second_frame_name).translation()});
            }
        });
    };

    // One wheel per contact interface, in the declaration's interface order,
    // as vehicle_project_preview.h states. The carrier-frame components R_BW
    // gives are the wheel body's own for the reason scene_observation's
    // scene_topology.h gives for SceneWheelPlacement; the contact declaration
    // check that reason needs has passed, as this function requires.
    const auto draw_wheels = [&](const configuration::VehicleContactDeclaration& contact) {
        std::unordered_map<std::string, Eigen::Matrix3d> rotation_body_from_profile_of_carrier;
        for (const configuration::VehicleContactCarrierDeclaration& carrier :
             contact.carriers) {
            rotation_body_from_profile_of_carrier.emplace(
                carrier.carrier_name, carrier.rotation_body_from_nonspinning_wheel_profile);
        }
        const double datum_magnitude_meters = wheel->wheel_lateral_datum_magnitude_meters;
        for (const configuration::VehicleContactInterfaceDeclaration& interface :
             contact.interfaces) {
            // +magnitude for the right wheel, -magnitude for the left: the
            // sign MakePoseConstants gives the lateral datum in configuration's
            // wheel-rail contact assembly.
            const double signed_lateral_datum_meters =
                interface.side == wheel_rail_contact::WheelSide::kRight ? datum_magnitude_meters
                                                                        : -datum_magnitude_meters;
            const multibody_model::RigidPose wheel_body = pose_of_body(interface.wheel_body_name);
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
                 wheel->nominal_rolling_radius_meters});
        }
    };
    for (const auto& block : input.blocks) {
        draw_mechanics(block.mechanics);
        if (wheel && block.contact)
            draw_wheels(*block.contact);
    }
    draw_mechanics(input.connections);
    return preview;
}

}  // namespace orvd::vehicle_project_editing::internal
