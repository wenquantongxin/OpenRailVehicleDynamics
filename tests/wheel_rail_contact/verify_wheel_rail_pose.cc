// The rail gauge datum derived from a rail profile, and the reduction of a
// wheelset placement to the four scalars the contact geometry solves against.

#include <array>
#include <cmath>
#include <cstdio>
#include <functional>
#include <string>
#include <string_view>
#include <vector>

#include <Eigen/Geometry>

#include "orvd/wheel_rail_contact/rail_gauge_datum.h"
#include "orvd/wheel_rail_contact/track_irregularity_field.h"
#include "orvd/wheel_rail_contact/wheel_rail_pose.h"

namespace {

using orvd::wheel_rail_contact::ComputeRailGaugeDatum;
using orvd::wheel_rail_contact::BuildContactPoseScalars;
using orvd::wheel_rail_contact::ProfilePoints;
using orvd::wheel_rail_contact::ProfileRole;
using orvd::wheel_rail_contact::RailGaugeDatum;
using orvd::wheel_rail_contact::WheelRailPoseConstants;
using orvd::wheel_rail_contact::WheelSide;

int failures = 0;

void Require(bool condition, std::string_view what) {
    if (!condition) {
        std::fprintf(stderr, "wheel rail pose: %.*s\n",
                     static_cast<int>(what.size()), what.data());
        ++failures;
    }
}

void RequireRefusal(const std::function<void()>& action, std::string_view fragment,
                    std::string_view what) {
    try {
        action();
    } catch (const std::exception& error) {
        if (std::string(error.what()).find(fragment) == std::string::npos) {
            std::fprintf(stderr,
                         "wheel rail pose: %.*s was refused for another reason: "
                         "%s\n",
                         static_cast<int>(what.size()), what.data(), error.what());
            ++failures;
        }
        return;
    }
    Require(false, what);
}

// A symmetric rail head: a flat-bottomed vee whose crown is at the origin and
// whose flanks rise linearly. Its gauge face at a stated depth is then known in
// closed form, which is what makes the datum checkable without a table.
ProfilePoints MakeSymmetricRailProfile(std::string identifier, double half_width,
                                       double flank_slope) {
    std::vector<double> lateral;
    std::vector<double> vertical;
    constexpr int kPoints = 401;
    for (int index = 0; index < kPoints; ++index) {
        const double at = -half_width + 2.0 * half_width *
                                            (static_cast<double>(index) /
                                             static_cast<double>(kPoints - 1));
        lateral.push_back(at);
        vertical.push_back(flank_slope * std::abs(at));
    }
    return ProfilePoints::FromAuthoredOrder(ProfileRole::kRail,
                                            std::move(identifier),
                                            std::move(lateral), std::move(vertical));
}

}  // namespace

int main() {
    // Independent SIMPACK constant-input experiment: g=4 mm, phi=2 mrad,
    // compatibility=0. The nominal z offset must rotate with the rail datum,
    // and the gauge shift must follow the rotation rather than precede it.
    for (const WheelSide side : {WheelSide::kLeft, WheelSide::kRight}) {
        const bool left = side == WheelSide::kLeft;
        WheelRailPoseConstants nominal;
        nominal.rail_lateral_datum_meters =
            left ? -0.7531523046603634 : 0.7531523046603634;
        nominal.rail_vertical_datum_meters = -0.00030563576342206955;
        nominal.rail_roll_radians = (left ? 1.0 : -1.0) * std::atan(0.025);
        nominal.wheel_lateral_datum_meters = left ? -0.75 : 0.75;
        nominal.nominal_rolling_radius_meters = 0.46;
        using orvd::wheel_rail_contact::PlaceRailSectionAtStation;
        using orvd::wheel_rail_contact::TrackIrregularityField;
        const std::array stations{0.0, 1.0};
        const std::array zero{0.0, 0.0};
        const std::array gauge{0.004, 0.004};
        const std::array roll{0.002, 0.002};
        const TrackIrregularityField level(stations, zero, stations, zero,
                                           stations, gauge, stations, roll);
        const auto placed = PlaceRailSectionAtStation(nominal, side, &level, 0.5);
        const double expected_y = left ? -0.7511501870851369 : 0.7511514096273755;
        const double expected_z = left ? -0.0018119387572686013 : 0.0012006684529671083;
        Require(std::abs(placed.OffsetInTrack().y() - expected_y) < 1e-14 &&
                    std::abs(placed.OffsetInTrack().z() - expected_z) < 1e-14,
                "gauge/roll placement differs from native rail-marker experiment");

        // A graded, narrowing track. Both the nominal origin and the profile
        // axes follow the tangent, the displacement stays in the track axes.
        const std::array y{-0.002, 0.004};
        const std::array z{0.001, -0.002};
        const std::array narrowing{0.002, 0.006};
        const TrackIrregularityField slopes(stations, y, stations, z, stations, narrowing,
                                            stations, roll);
        const auto section = PlaceRailSectionAtStation(nominal, side, &slopes, 0.5);
        const double shift = left ? 0.002 : -0.002;
        const Eigen::Vector3d displacement(0.0, 0.001 + shift, -0.0005);
        const Eigen::Matrix3d tangent =
            (Eigen::AngleAxisd(std::atan(0.006 + shift), Eigen::Vector3d::UnitZ()) *
             Eigen::AngleAxisd(std::atan(0.003), Eigen::Vector3d::UnitY())).toRotationMatrix();
        const Eigen::Vector3d expected = displacement +
            tangent * Eigen::Vector3d(0.0, expected_y - shift, expected_z);
        Require((section.OffsetInTrack() - expected).norm() < 1e-14,
                "slopes did not rotate the nominal rail datum about the displaced track");
        const Eigen::Matrix3d frame = section.RotationIn(Eigen::Matrix3d::Identity());
        Require((frame - tangent * Eigen::AngleAxisd(
                     nominal.rail_roll_radians + 0.002, Eigen::Vector3d::UnitX())).norm() < 1e-14,
                "rail excitation or laying cant was applied twice");
    }

    const double half_width = 0.037;
    const double flank_slope = 1.0;
    const ProfilePoints rail =
        MakeSymmetricRailProfile("synthetic_rail", half_width, flank_slope);
    const double gauge = 1.435;
    const double depth = 0.016;

    {
        // Three equally spaced chords give y = a t, z = a (3 - |t|) t² / 2 for |t| <= 1.
        constexpr double a = 0.02;
        const auto rounded = ProfilePoints::FromAuthoredOrder(
            ProfileRole::kRail, "rounded", {-a, 0.0, a}, {a, 0.0, a});
        const auto face = [&](double slope, double depth) {
            return ComputeRailGaugeDatum(rounded, gauge, depth, std::atan(slope),
                                         WheelSide::kRight).gauge_face_offset_meters;
        };
        // At t = -1/2 the uncanted head is 5a/16 below the crown. After canting
        // by atan(8/9), this same point is the innermost point, above the measuring line.
        Require(std::abs(face(0.0, 5.0 * a / 16.0) - 0.5 * a) < 1e-14,
                "the gauge face was measured on the chords of a rounded rail");
        Require(std::abs(face(8.0 / 9.0, a) - 2.0 * a / std::sqrt(145.0)) < 1e-14,
                "the gauge ignored the widest point above the measuring line");
    }

    {
        // With the rail laid flat, the vee's gauge face sits exactly one
        // measuring depth from the crown, divided by the flank slope.
        const RailGaugeDatum right =
            ComputeRailGaugeDatum(rail, gauge, depth, 0.0, WheelSide::kRight);
        const double expected_face = depth / flank_slope;
        Require(std::abs(right.gauge_face_offset_meters - expected_face) < 1.0e-12,
                "the gauge face of a flat-laid vee is not where its slope puts it");
        Require(std::abs(right.lateral_datum_meters -
                         (0.5 * gauge + expected_face)) < 1.0e-12,
                "the rail datum is not the half gauge plus the gauge face offset");
        Require(right.roll_radians == 0.0,
                "a rail laid without cant was given a roll");

        const RailGaugeDatum left =
            ComputeRailGaugeDatum(rail, gauge, depth, 0.0, WheelSide::kLeft);
        Require(left.lateral_datum_meters == -right.lateral_datum_meters &&
                    left.gauge_face_offset_meters == right.gauge_face_offset_meters,
                "the two rails of a symmetric pair are not mirror images");
    }

    {
        // Canting the rail moves the gauge face, and the two rails move in
        // opposite directions. A datum that ignored the cant would return the
        // same number for both.
        const double cant = std::atan(1.0 / 40.0);
        const RailGaugeDatum right =
            ComputeRailGaugeDatum(rail, gauge, depth, cant, WheelSide::kRight);
        const RailGaugeDatum left =
            ComputeRailGaugeDatum(rail, gauge, depth, cant, WheelSide::kLeft);
        Require(right.roll_radians == -cant && left.roll_radians == cant,
                "the two rails were not given opposite rolls");
        const RailGaugeDatum flat =
            ComputeRailGaugeDatum(rail, gauge, depth, 0.0, WheelSide::kRight);
        Require(std::abs(right.gauge_face_offset_meters -
                         flat.gauge_face_offset_meters) > 1.0e-5,
                "canting the rail did not move its gauge face");
        Require(std::abs(right.gauge_face_offset_meters -
                         left.gauge_face_offset_meters) < 1.0e-12,
                "a symmetric profile gave its two canted rails different faces");
        // The measuring depth is measured from the crown, and canting moves the
        // crown, so the two must be found together.
        Require(std::abs(right.lateral_datum_meters +
                         left.lateral_datum_meters) < 1.0e-12,
                "the canted pair is not symmetric about the track centre");
    }

    {
        // A deeper measuring line finds a wider face on a vee, linearly.
        const RailGaugeDatum shallow =
            ComputeRailGaugeDatum(rail, gauge, 0.008, 0.0, WheelSide::kRight);
        const RailGaugeDatum deep =
            ComputeRailGaugeDatum(rail, gauge, 0.016, 0.0, WheelSide::kRight);
        Require(std::abs(deep.gauge_face_offset_meters -
                         2.0 * shallow.gauge_face_offset_meters) < 1.0e-12,
                "doubling the measuring depth did not double the face offset on "
                "a straight flank");
    }

    RequireRefusal(
        [&] {
            (void)ComputeRailGaugeDatum(rail, gauge, 0.5, 0.0, WheelSide::kRight);
        },
        "no gauge face", "a measuring depth below the whole profile");
    RequireRefusal(
        [&] {
            const ProfilePoints wheel = ProfilePoints::FromAuthoredOrder(
                ProfileRole::kWheel, "synthetic_wheel",
                std::vector<double>{-0.03, 0.0, 0.03},
                std::vector<double>{0.0, -0.001, -0.002});
            (void)ComputeRailGaugeDatum(wheel, gauge, depth, 0.0, WheelSide::kRight);
        },
        "is a wheel profile", "a wheel profile handed to a rail construction");

    // Start from a wheel marker of known transverse coordinates. Move
    // one radius back to its axle, then recover the marker and pair angles.
    for (double roll : {-0.06, 0.0, 0.043}) {
        for (double yaw : {-0.035, 0.0, 0.025}) {
            const Eigen::Matrix3d frame =
                (Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX()) *
                 Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ())).toRotationMatrix();
            const Eigen::Vector3d marker(0.0, -0.011, 0.00027);
            const Eigen::Vector3d center = marker - 0.42 * frame.col(2);
            const auto pose = BuildContactPoseScalars(center, frame.col(1), 0.42);
            const Eigen::Vector3d relative = frame.transpose() * marker;
            Require(std::abs(pose.roll_radians - roll) < 1e-15 &&
                        std::abs(pose.yaw_radians - yaw) < 1e-15,
                    "the axle in the rail frame gave the wrong roll or yaw");
            Require(std::abs(pose.lateral_offset_meters * std::cos(yaw) - relative.y()) < 1e-15 &&
                        std::abs(pose.vertical_raise_meters + relative.z()) < 1e-15,
                    "wheel marker separation was lost in reduction to the transverse plane");
        }
    }

    if (failures != 0) {
        return 1;
    }
    std::puts("wheel rail pose verified");
    return 0;
}
