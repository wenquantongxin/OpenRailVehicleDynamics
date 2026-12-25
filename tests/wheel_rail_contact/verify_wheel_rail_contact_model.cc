// The assembled contact model: geometry, normal law, creepages and tangential
// solution, reduced to a paired wrench.
//
// The stages are checked individually elsewhere. What is checked here is what
// only the assembly can get wrong: that the frame the creepages are resolved in
// is the frame the force is written in, that the wrench is the force each stage
// actually produced, that the two halves survive being moved, and that a patch
// which is geometrically touching but carrying nothing does not become a force.

#include <cmath>
#include <cstdio>
#include <functional>
#include <string>
#include <string_view>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include "allocation_probe.h"
#include "orvd/wheel_rail_contact/wheel_rail_contact_model.h"

namespace {

using orvd::test::AllocationScope;
using orvd::wheel_rail_contact::ContactPoseScalars;
using orvd::wheel_rail_contact::ContactPatch;
using orvd::wheel_rail_contact::ProfilePoints;
using orvd::wheel_rail_contact::ProfileRole;
using orvd::wheel_rail_contact::SpatialWrench;
using orvd::wheel_rail_contact::TransportWrench;
using orvd::wheel_rail_contact::WheelProfilePreprocessingConfiguration;
using orvd::wheel_rail_contact::WheelRailContactConfiguration;
using orvd::wheel_rail_contact::WheelRailContactInput;
using orvd::wheel_rail_contact::WheelRailContactModel;
using orvd::wheel_rail_contact::WheelRailContactResult;
using orvd::wheel_rail_contact::WheelRailContactWorkspace;
using orvd::wheel_rail_contact::WheelSide;

int failures = 0;

void Require(bool condition, std::string_view what) {
    if (!condition) {
        std::fprintf(stderr, "wheel rail contact model: %.*s\n",
                     static_cast<int>(what.size()), what.data());
        ++failures;
    }
}

void RequireClose(double actual, double expected, double relative_tolerance,
                  std::string_view what) {
    const double scale = std::max(std::abs(expected), 1.0e-30);
    if (!(std::abs(actual - expected) <= relative_tolerance * scale)) {
        std::fprintf(stderr,
                     "wheel rail contact model: %.*s (expected %.17g, got %.17g, "
                     "relative %.3g)\n",
                     static_cast<int>(what.size()), what.data(), expected, actual,
                     std::abs(actual - expected) / scale);
        ++failures;
    }
}

ProfilePoints Sample(ProfileRole role, std::string identifier, double half_width,
                     int points, const std::function<double(double)>& height) {
    std::vector<double> lateral;
    std::vector<double> vertical;
    for (int index = 0; index < points; ++index) {
        const double at = -half_width +
                          2.0 * half_width * (static_cast<double>(index) /
                                              static_cast<double>(points - 1));
        lateral.push_back(at);
        vertical.push_back(height(at));
    }
    return ProfilePoints::FromAuthoredOrder(role, std::move(identifier),
                                            std::move(lateral), std::move(vertical));
}

constexpr double kNominalRadius = 0.42;
constexpr double kConeSlope = 0.05;
constexpr double kCrownCurvature = 1.667;
constexpr double kSpeed = 16.666666666666668;

WheelRailContactConfiguration Configuration() {
    // The laying cant is left out of this fixture so that the frame angle is
    // the rail's own surface slope and nothing else. The cant's arithmetic is
    // checked in the geometry's own tests; mixing it in here would only make
    // the angles below harder to write down.
    WheelRailContactConfiguration configuration{
        .geometry = orvd::wheel_rail_contact::ContactGeometryConfiguration(0.0)};
    configuration.geometry.nominal_rolling_radius_meters = kNominalRadius;
    configuration.tangential.longitudinal_cells = 21;
    configuration.tangential.lateral_strips = 21;
    configuration.tangential.refinement_width = 0.01;
    return configuration;
}

Eigen::Vector3d RailMaterialPoint(const WheelRailContactInput& input,
                                  const ContactPatch& patch) {
    return input.rail_frame.origin_track_meters +
           input.rail_frame.rotation_track_from_profile *
               Eigen::Vector3d(patch.rail_reference_longitudinal_meters,
                               patch.rail_reference_lateral_meters,
                               patch.rail_reference_vertical_meters);
}

}  // namespace

int main() {
    const WheelProfilePreprocessingConfiguration no_preparation;
    // A coned wheel on a crowned rail: the contact then sits off the crown, at
    // a real angle, which is what makes the frame and the spin non-trivial.
    const ProfilePoints wheel =
        Sample(ProfileRole::kWheel, "coned_wheel", 0.05, 1001,
               [](double at) { return kConeSlope * at; });
    const ProfilePoints rail =
        Sample(ProfileRole::kRail, "crowned_rail", 0.06, 1201,
               [](double at) { return kCrownCurvature * at * at; });

    const WheelRailContactModel model(wheel, rail, WheelSide::kRight, no_preparation,
                                      Configuration());
    WheelRailContactWorkspace workspace;

    // The wheel's axle sits one nominal radius above the rail datum, and the
    // rail's own frame is the track's.
    const Eigen::Vector3d axle(0.0, 0.0, -kNominalRadius);

    WheelRailContactInput resting;
    resting.pose.roll_radians = 0.0;
    resting.pose.yaw_radians = 0.0;
    resting.pose.lateral_offset_meters = 0.0;
    resting.pose.vertical_raise_meters = 2.75e-4;
    resting.wheel.origin_track_meters = axle;

    {
        // A wheelset pressed into the rail and not moving. Nothing creeps, so
        // the whole force is normal — and being normal is checkable: it must be
        // exactly the negative of the normal force along the contact frame's
        // third axis.
        const WheelRailContactResult result = model.Evaluate(resting, workspace);
        Require(result.count == 1, "a resting wheel produced other than one patch");
        Require(result.geometric_patch_count == 1, "one geometric patch expected");
        if (result.count == 1) {
            const auto& patch = result.patches[0];
            Require(patch.geometry.vertical_penetration_meters > 3.0e-5 &&
                        patch.geometry.vertical_penetration_meters < 5.0e-4,
                    "the resting fixture is not at a plausible penetration");
            Require(patch.normal.in_contact && patch.normal.normal_force_newtons > 0.0,
                    "a pressed wheel carried no normal force");
            RequireClose(patch.normal.damping_force_newtons, 0.0, 0.0,
                         "a stationary wheel acquired a damping force");
            Require(patch.creepages.longitudinal == 0.0 &&
                        patch.creepages.lateral == 0.0 &&
                        patch.creepages.spin_per_meter == 0.0,
                    "a stationary wheel acquired a creepage");
            Require(patch.tangential.longitudinal_force_newtons == 0.0 &&
                        patch.tangential.lateral_force_newtons == 0.0,
                    "a stationary wheel acquired a tangential force");

            // The force is purely normal, and the normal is the one built from
            // the rail's slope angle. This is the check that the frame the
            // force is written in is the frame the model says it is.
            const double angle = patch.geometry.rail_slope_angle_radians;
            const Eigen::Vector3d normal(0.0, -std::sin(angle), std::cos(angle));
            const Eigen::Vector3d expected =
                -patch.normal.normal_force_newtons * normal;
            Require((patch.wrench.rail_on_wheel.force_newtons - expected)
                            .cwiseAbs()
                            .maxCoeff() < 1.0e-9,
                    "the wrench is not the normal force along the contact "
                    "normal");
            // A wheel on a rail is pushed up, and up is the negative vertical.
            Require(patch.wrench.rail_on_wheel.force_newtons.z() < 0.0,
                    "the contact pushed the wheel down");
            // The contact sits where the cone's slope matches the crown's, off
            // the crown itself.
            RequireClose(patch.geometry.centroid_lateral_meters,
                         kConeSlope / (2.0 * kCrownCurvature), 5.0e-2,
                         "the coned wheel did not settle where its slope matches "
                         "the crown's");
            Require(std::abs(angle) > 0.04,
                    "the fixture's contact angle is too small to discriminate");
        }
    }

    {
        // A flange-angle cone against a parallel, crowned surface. The
        // overlap depth is h - 6y² on either side, so the centroid is at
        // y = 0. The normal must reverse its lateral component on mirroring.
        const auto flange = Sample(ProfileRole::kWheel, "flange", 0.02, 401,
                                   [](double y) { return 1.5 * y; });
        const auto shoulder = Sample(ProfileRole::kRail, "shoulder", 0.025, 501,
                                     [](double y) { return 1.5 * y + 6.0 * y * y; });
        for (const auto side : {WheelSide::kLeft, WheelSide::kRight}) {
            WheelRailContactModel pair(flange, shoulder, side, no_preparation, Configuration());
            WheelRailContactWorkspace local;
            const double slope = side == WheelSide::kLeft ? -1.5 : 1.5;
            const Eigen::Vector3d normal = Eigen::Vector3d(0.0, -slope, 1.0).normalized();
            for (const double depth : {-1e-5, 1e-4, -1e-5}) {
                auto input = resting;
                input.pose.vertical_raise_meters = -depth;
                input.wheel.origin_track_meters.z() += depth;
                const auto result = pair.Evaluate(input, local);
                Require(result.count == (depth > 0 ? 1u : 0u),
                        "contact did not follow the opening and closing flange gap");
                if (result.count == 1) {
                    const auto& patch = result.patches[0];
                    const auto& force = patch.wrench.rail_on_wheel.force_newtons;
                    Require((force.normalized() + normal).norm() < 1e-10,
                            "the flange reaction did not follow the mirrored rail normal");
                }
            }
        }
    }

    {
        // Rigidly rotate both contacting profiles and all physical velocities.
        // Relative geometry and contact scalars stay fixed; the resulting
        // force must rotate by the same angle.
        auto moving = resting;
        moving.wheel.origin_velocity_track_meters_per_second =
            Eigen::Vector3d(kSpeed, 0.03, 0.02);
        moving.wheel.angular_velocity_track_radians_per_second =
            Eigen::Vector3d(0.01, -kSpeed / kNominalRadius, 0.02);
        moving.wheel.station_rate_meters_per_second = kSpeed;
        moving.wheel.creep_reference_rotation_rate_radians_per_second =
            -kSpeed / kNominalRadius;
        const auto original = model.Evaluate(moving, workspace);
        const Eigen::Matrix3d rotation =
            (Eigen::AngleAxisd(-0.017, Eigen::Vector3d::UnitZ()) *
             Eigen::AngleAxisd(0.008, Eigen::Vector3d::UnitY()) *
             Eigen::AngleAxisd(0.02, Eigen::Vector3d::UnitX())).toRotationMatrix();
        auto rolled = moving;
        rolled.rail_frame.origin_track_meters =
            rotation * moving.rail_frame.origin_track_meters;
        rolled.rail_frame.rotation_track_from_profile =
            rotation * moving.rail_frame.rotation_track_from_profile;
        rolled.wheel.origin_track_meters = rotation * moving.wheel.origin_track_meters;
        rolled.wheel.rotation_track_from_profile =
            rotation * moving.wheel.rotation_track_from_profile;
        rolled.wheel.origin_velocity_track_meters_per_second =
            rotation * moving.wheel.origin_velocity_track_meters_per_second;
        rolled.wheel.angular_velocity_track_radians_per_second =
            rotation * moving.wheel.angular_velocity_track_radians_per_second;
        const auto transformed = model.Evaluate(rolled, workspace);
        Require(original.count == 1 && transformed.count == 1,
                "rigid rotation lost the loaded contact patch");
        if (original.count == 1 && transformed.count == 1) {
            const auto& a = original.patches[0];
            const auto& b = transformed.patches[0];
            Require((b.wrench.rail_on_wheel.force_newtons -
                     rotation * a.wrench.rail_on_wheel.force_newtons).norm() < 1e-8,
                    "rotation did not rotate the normal and tangential force frame");
            Require(std::abs(b.approach_speed_meters_per_second -
                             a.approach_speed_meters_per_second) < 1e-14 &&
                        std::abs(b.creepages.longitudinal - a.creepages.longitudinal) < 1e-14 &&
                        std::abs(b.creepages.lateral - a.creepages.lateral) < 1e-14 &&
                        std::abs(b.creepages.spin_per_meter -
                                 a.creepages.spin_per_meter) < 1e-14,
                    "rigid rotation changed the physical creepages");
        }
    }

    // Rolling forward. The wheel's rotation rate is chosen so that the contact
    // point's own velocity vanishes — pure rolling — which leaves the spin as
    // the only creepage. Finding it needs the contact point, so the fixture
    // solves once to locate it and then rolls.
    WheelRailContactInput rolling = resting;
    rolling.wheel.origin_velocity_track_meters_per_second =
        Eigen::Vector3d(kSpeed, 0.0, 0.0);
    rolling.wheel.station_rate_meters_per_second = kSpeed;
    {
        const WheelRailContactResult located = model.Evaluate(resting, workspace);
        Require(located.count == 1, "the locating solve lost its patch");
        if (located.count == 1) {
            // Tune pure rolling with the lever of the rail material point.
            const double lever =
                RailMaterialPoint(resting, located.patches[0].geometry).z() -
                axle.z();
            const double rate = -kSpeed / lever;
            rolling.wheel.angular_velocity_track_radians_per_second =
                Eigen::Vector3d(0.0, rate, 0.0);
            rolling.wheel.creep_reference_rotation_rate_radians_per_second = rate;
        }
    }

    {
        // Pure rolling on a tilted contact. The two translational creepages
        // vanish and the spin does not, because the wheel's own rotation
        // resolved onto a tilted normal is a rotation about that normal. A
        // model that produced no force here would be losing a real part of the
        // guidance force.
        const WheelRailContactResult result = model.Evaluate(rolling, workspace);
        Require(result.count == 1, "a rolling wheel produced other than one patch");
        if (result.count == 1) {
            const auto& patch = result.patches[0];
            Require(std::abs(patch.creepages.longitudinal) < 1.0e-6 &&
                        std::abs(patch.creepages.lateral) < 1.0e-6,
                    "the pure-rolling fixture has a translational creepage, so it "
                    "does not isolate the spin");
            Require(std::abs(patch.creepages.spin_per_meter) > 0.05,
                    "a tilted rolling contact produced no spin");
            Require(std::abs(patch.tangential.lateral_force_newtons) > 1.0,
                    "spin alone produced no lateral force");
            RequireClose(patch.friction_coefficient,
                         Configuration().friction.static_coefficient, 1.0e-6,
                         "a contact with no translational creepage did not keep "
                         "its static friction");
        }
    }

    {
        // A driven wheel. The longitudinal creepage now dominates, and the
        // whole chain must respect the bound the tangential stage reports.
        WheelRailContactInput driven = rolling;
        driven.wheel.angular_velocity_track_radians_per_second *= 1.01;
        driven.wheel.creep_reference_rotation_rate_radians_per_second *= 1.01;
        const WheelRailContactResult result = model.Evaluate(driven, workspace);
        Require(result.count == 1, "a driven wheel produced other than one patch");
        if (result.count == 1) {
            const auto& patch = result.patches[0];
            Require(patch.creepages.longitudinal != 0.0,
                    "over-rotating the wheel produced no longitudinal creepage");
            Require(patch.friction_coefficient <
                        Configuration().friction.static_coefficient,
                    "a slipping contact kept its static friction");

            // The wrench, rebuilt here from the two force stages and the frame
            // angle rather than taken from the model. Every sign in the
            // assembly is in this one comparison.
            const double angle = patch.geometry.rail_slope_angle_radians;
            Eigen::Matrix3d frame;
            frame << 1.0, 0.0, 0.0,
                     0.0, std::cos(angle), -std::sin(angle),
                     0.0, std::sin(angle), std::cos(angle);
            const Eigen::Vector3d expected =
                frame * Eigen::Vector3d(patch.tangential.longitudinal_force_newtons,
                                        patch.tangential.lateral_force_newtons,
                                        -patch.normal.normal_force_newtons);
            Require((patch.wrench.rail_on_wheel.force_newtons - expected)
                            .cwiseAbs()
                            .maxCoeff() < 1.0e-9,
                    "the emitted wrench is not the force the two stages "
                    "produced, rotated by the contact frame");
            Require(patch.wrench.rail_on_wheel.moment_newton_meters ==
                        Eigen::Vector3d::Zero(),
                    "a moment accompanied the force at the contact point, which "
                    "this formulation suppresses");
        }
    }

    {
        // The pair survives being moved. Transporting both halves to any other
        // point leaves them cancelling — and transporting then negating is the
        // same as negating then transporting, which is what lets a consumer
        // reduce the two sides about different points safely.
        const WheelRailContactResult result = model.Evaluate(rolling, workspace);
        Require(result.count == 1, "the transport fixture lost its patch");
        if (result.count == 1) {
            const auto& patch = result.patches[0];
            const Eigen::Vector3d elsewhere(1.7, -0.9, 2.3);
            const SpatialWrench moved_wheel = TransportWrench(
                patch.wrench.rail_on_wheel, patch.wrench.contact_point_meters,
                elsewhere);
            const SpatialWrench moved_rail = TransportWrench(
                patch.wrench.wheel_on_rail, patch.wrench.contact_point_meters,
                elsewhere);
            Require((moved_wheel.force_newtons + moved_rail.force_newtons)
                            .cwiseAbs()
                            .maxCoeff() == 0.0,
                    "the transported pair's forces do not cancel");
            Require((moved_wheel.moment_newton_meters +
                     moved_rail.moment_newton_meters)
                            .cwiseAbs()
                            .maxCoeff() < 1.0e-9,
                    "the transported pair's moments do not cancel");
            // Moving a force off its own line of action produces a moment. If
            // it did not, this check would pass for a broken transport too.
            Require(moved_wheel.moment_newton_meters.norm() > 1.0,
                    "moving the wrench a metre and a half produced no moment, so "
                    "this fixture cannot tell a working transport from a "
                    "no-op");
        }
    }

    {
        // Two separate contacts, one loading and one unloading. Check
        // virtual work at the axle for each before summing their moments.
        const auto cylinder = Sample(ProfileRole::kWheel, "cylinder", 0.05, 1001,
                                     [](double) { return 0.0; });
        const auto twin = Sample(ProfileRole::kRail, "two_crowns", 0.06, 1201,
                                 [](double y) {
                                     const double d = y * y - 1.0e-4;
                                     return 1.5e4 * d * d;
                                 });
        for (const auto side : {WheelSide::kLeft, WheelSide::kRight}) {
            WheelRailContactModel pair(cylinder, twin, side, no_preparation, Configuration());
            WheelRailContactWorkspace local;
            auto input = rolling;
            input.pose.vertical_raise_meters = -1.0e-4;
            input.pose.yaw_radians = 0.02;
            input.wheel.angular_velocity_track_radians_per_second.x() = 1.0;
            input.rail_frame.rotation_track_from_profile =
                Eigen::AngleAxisd(0.001, Eigen::Vector3d::UnitY()).toRotationMatrix();
            const auto result = pair.Evaluate(input, local);
            Require(result.count == 2, "both crowns must carry the wheel");
            if (result.count != 2) continue;
            Require(result.patches[0].normal.damping_force_newtons *
                        result.patches[1].normal.damping_force_newtons < 0.0,
                    "the two contacts did not have opposite damping signs");
            for (std::size_t i = 0; i < result.count; ++i) {
                const auto& patch = result.patches[i];
                const Eigen::Vector3d r = RailMaterialPoint(input, patch.geometry);
                const auto& normal = patch.contact_frame.normal_track;
                const auto& v = input.wheel.origin_velocity_track_meters_per_second;
                const auto& w = input.wheel.angular_velocity_track_radians_per_second;
                const auto& point = patch.wrench.contact_point_meters;
                Require((point - r).norm() < 1e-15, "force and velocity points differ");
                const SpatialWrench whole =
                    TransportWrench(patch.wrench.rail_on_wheel, point, axle);
                Require((whole.moment_newton_meters -
                         (r - axle).cross(whole.force_newtons)).norm() < 1e-10,
                        "wrong force moment about the axle");
                const double nd = patch.normal.damping_force_newtons;
                const auto damping = TransportWrench(
                    {Eigen::Vector3d::Zero(), -nd * normal}, point, axle);
                const double work = -v.dot(damping.force_newtons) -
                                    w.dot(damping.moment_newton_meters);
                Require(work > 0 && std::abs(work - nd * patch.approach_speed_meters_per_second)
                                      < 1e-10,
                        "damping power at the axle differs from the local dissipation");
            }
        }
    }

    {
        // A wheel lifted clear carries nothing, and a wheel separating fast
        // enough carries nothing either — the geometry still sees the overlap,
        // and the model reports the difference rather than emitting a patch
        // with no load.
        WheelRailContactInput lifted = resting;
        lifted.pose.vertical_raise_meters = 0.01;
        const WheelRailContactResult clear = model.Evaluate(lifted, workspace);
        Require(clear.count == 0 && clear.geometric_patch_count == 0,
                "a wheel held clear of the rail produced a patch");

        WheelRailContactInput flying = resting;
        flying.wheel.origin_velocity_track_meters_per_second =
            Eigen::Vector3d(0.0, 0.0, -100.0);
        const WheelRailContactResult separating = model.Evaluate(flying, workspace);
        Require(separating.geometric_patch_count == 1,
                "the separating fixture is not geometrically in contact");
        Require(separating.count == 0,
                "a patch whose damping cancelled its elastic force was emitted "
                "as a force");
    }
    {
        // Preparing capacities does not populate either exact-input cache. A
        // first real evaluation through that cold cache, followed by exact
        // repeats, must all remain free of ordinary C++ allocations.
        WheelRailContactWorkspace allocation_workspace;
        model.PrepareWorkspace(allocation_workspace);
        double sink = 0.0;
        const AllocationScope scope;
        for (int step = 0; step < 8; ++step) {
            const WheelRailContactResult result =
                model.Evaluate(rolling, allocation_workspace);
            sink += result.patches[0].normal.normal_force_newtons;
        }
        Require(scope.allocations() == 0,
                "a prepared cold-cache or exact-repeat contact evaluation "
                "called ordinary C++ operator new/new[]");
        Require(sink > 0.0, "the allocation sweep produced no force");
    }

    if (failures != 0) {
        return 1;
    }
    std::puts("wheel rail contact model verified");
    return 0;
}
