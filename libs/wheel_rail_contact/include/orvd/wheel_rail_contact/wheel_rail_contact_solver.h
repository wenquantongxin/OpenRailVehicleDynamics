#pragma once

#include <array>
#include <cstddef>
#include <memory>
#include <span>

#include <Eigen/Core>

#include "orvd/wheel_rail_contact/contact_wrench.h"
#include "orvd/wheel_rail_contact/wheel_rail_pose.h"

// What a wheel-rail force source asks of a contact theory, and what it gets
// back.
//
// The asking side places each wheel and its rail in the track frame and states
// how the wheel moves. The theory answers with the loaded patches and what each
// does to the wheel. How the placement follows from a multibody state, and how
// the loads reach the wheel bodies, is the asking side's and the same for every
// theory.

namespace orvd::wheel_rail_contact {

inline constexpr std::size_t kMaxContactPatches = 16;

// Where the rail's own cross-section sits, in the track frame.
struct RailProfileFrame {
    Eigen::Vector3d origin_track_meters{Eigen::Vector3d::Zero()};
    Eigen::Matrix3d rotation_track_from_profile{Eigen::Matrix3d::Identity()};
};

// The rigid motion of the wheel profile's datum, in the track frame.
//
// The origin is on the axle at authored profile coordinates y=0, z=0. Putting
// the lateral wheelset-to-profile datum into this origin avoids carrying the
// same datum a second time through the contact model. The orientation maps the
// profile coordinates [circumferential x, lateral y, radial-down z] into the
// track frame and deliberately excludes wheel spin: an axisymmetric profile
// does not change its geometry when the wheel spins. The angular velocity, in
// contrast, is the wheel body's actual angular velocity and includes spin.
struct WheelProfileRigidMotion {
    Eigen::Vector3d origin_track_meters{Eigen::Vector3d::Zero()};
    Eigen::Matrix3d rotation_track_from_profile{Eigen::Matrix3d::Identity()};
    Eigen::Vector3d origin_velocity_track_meters_per_second{
        Eigen::Vector3d::Zero()};
    Eigen::Vector3d angular_velocity_track_radians_per_second{
        Eigen::Vector3d::Zero()};
    // How fast the contact advances along the line.
    double arc_rate_meters_per_second{0.0};
    // The wheel's rotation about its own axle, negative running forward.
    double wheel_pitch_rate_radians_per_second{0.0};
};

struct WheelRailContactInput {
    ContactPoseScalars pose;
    RailProfileFrame rail_frame;
    WheelProfileRigidMotion wheel;
};

// What one loaded patch does to the wheel, in the track frame: the wrench of
// the rail, reduced about the point. The rest says the same in the patch's own
// frame.
struct ContactPatchLoad {
    Eigen::Vector3d point_meters{Eigen::Vector3d::Zero()};
    SpatialWrench rail_on_wheel;
    double normal_force_newtons{0.0};
    double longitudinal_force_newtons{0.0};
    double lateral_force_newtons{0.0};
    double longitudinal_creepage{0.0};
    double lateral_creepage{0.0};
    // Inclination of the normal projected into the track cross-section.
    double contact_frame_angle_radians{0.0};
};

struct WheelContactLoad {
    std::array<ContactPatchLoad, kMaxContactPatches> patches{};
    std::size_t patch_count{0};
};

// One wheel to be solved. The solver writes the patch count and that many
// patches.
struct WheelContactTask {
    WheelSide side{WheelSide::kRight};
    const WheelRailContactInput* input{nullptr};
    WheelContactLoad* load{nullptr};
};

// A theory of wheel-rail contact. It is immutable; threads share it and bring
// their workspaces.
class WheelRailContactSolver {
  public:
    // The buffers of one call at a time.
    class Workspace {
      public:
        virtual ~Workspace() = default;
    };

    virtual ~WheelRailContactSolver() = default;

    // Whether a call is given every wheel to be solved. Otherwise a call is
    // given one wheel, and the calls run side by side.
    [[nodiscard]] virtual bool TakesAllWheelsAtOnce() const = 0;

    // Sized in full: a later call allocates nothing.
    [[nodiscard]] virtual std::unique_ptr<Workspace> CreateWorkspace() const = 0;

    // The same input gives the same load to the last bit, in any workspace and
    // beside any other wheels.
    virtual void Evaluate(std::span<const WheelContactTask> wheels,
                          Workspace& workspace) const = 0;

    // The radius that sets the spin of a wheel in this pose when the vehicle
    // starts to run. The vehicle may still stand.
    [[nodiscard]] virtual double CalcEffectiveRollingRadius(
        WheelSide side, const WheelRailContactInput& input,
        Workspace& workspace) const = 0;
};

}  // namespace orvd::wheel_rail_contact
