#pragma once

#include <Eigen/Core>

#include "orvd/wheel_rail_contact/rail_gauge_datum.h"

// Where one wheel sits relative to one rail, reduced to the four numbers the
// contact geometry needs.
//
// The contact between a wheel and a rail is solved in the plane across the
// track, and this is where the three-dimensional wheelset state becomes that
// plane. What comes out is a roll, a yaw and two offsets, all measured between
// the wheel's own profile datum and the rail's — not between body origins, and
// not in the track frame. The reduction is of the *pose*; nothing about the
// line or the vehicle's motion becomes two-dimensional by it.
//
// Two frames are involved and they are deliberately different. The offsets are
// resolved in the rail's own axes, which are the track axes rolled by the
// laying cant plus roll excitation. The pair roll is measured against the local
// tangential rail frame, which is the cant frame further yawed and pitched by
// the alignment and level irregularity slopes. A single frame for all three
// would be tidier and would misplace the wheel.
//
// The vertical offset comes out positive upward, against this project's
// downward vertical convention everywhere else. That is not an oversight: it is
// how far the wheel is raised above the rail, and a penetration is then a
// negative raise. The sign is stated in the field's name so nobody has to
// remember it.
//
// ## Irregularity is an input here, not an assumption
//
// The rail does not run exactly where the line says it runs, and the reference
// model carries the difference as four numbers per wheel station: a lateral and
// a vertical displacement of the rail, and their two longitudinal slopes. The
// total gauge narrowing and common roll first place the nominal rail datum;
// gauge slopes enter each side's lateral slope with opposite half signs. All
// four are inputs to this construction, and they are what `TrackIrregularity`
// below is. `WheelRailContactForcePlan` now samples an immutable station field
// and passes these quantities through the general construction; an explicitly
// absent field supplies four zeros without changing the path.
//
// With all four zero the pair yaw becomes the wheelset yaw, the pair roll
// becomes the wheelset roll minus the rail's laying cant, and the nominal
// rolling radius loses its pitch shortening. That is a limit in exact real
// arithmetic, not a bit-level identity: the general path still forms a rotation
// product and takes an `atan2`, and at a general attitude the two can differ in
// the last place. Do not write a test that demands they agree bit-for-bit; do
// not replace the general path with the limit.
//
// What this scalar reduction does NOT carry is the rail profile's own rigid
// transform, the effective station the sample is taken at, or material-point
// relative velocity. The force plan forms the first two alongside this input;
// both production contact personalities keep rail material velocity zero
// and supply the wheel's genuine rigid-point velocity directly to the contact
// model rather than re-deriving it from these four scalars.

namespace orvd::wheel_rail_contact {

// Which longitudinal origin a placed rail cross-section uses.
//
// A track-station origin leaves the authored rail profile at the local track
// frame's own longitudinal origin.  A profile-coordinate origin translates it
// along its own first axis until the wheel-to-rail longitudinal coordinate is
// exactly the difference between the effective profile station and the shared
// carrier station.  The latter is the active GZ18 reference-model semantics.
// This is fixed with the contact personality; it is not a runtime switch.
enum class RailProfileOriginMode {
    kTrackStation,
    kProfileCoordinate,
};

// Applies the selected longitudinal-origin convention to an already placed
// rail profile frame.
//
// The wheel argument is the wheel-body origin, not the authored wheel-profile
// datum.  At non-zero yaw that datum is displaced longitudinally by the axle
// reach; using it here would apply the same station correction twice.  The
// track-station mode returns `rail_origin_in_track_meters` unchanged.
//
// Throws nothing and allocates nothing.
[[nodiscard]] Eigen::Vector3d PlaceRailProfileLongitudinalOrigin(
    RailProfileOriginMode mode,
    const Eigen::Vector3d& rail_origin_in_track_meters,
    const Eigen::Matrix3d& rotation_track_from_rail_profile,
    const Eigen::Vector3d& wheel_body_origin_in_track_meters,
    double effective_station_offset_meters);

// The datum geometry one wheel/rail pair carries. A personality owns nominal
// constants; ApplyGaugeAndRollIrregularity produces the local rail placement
// for one station without modifying those nominal constants.
struct WheelRailPoseConstants {
    // Where the rail profile's origin sits across and along the track's
    // vertical, and how the rail is rolled. The first and third come from the
    // gauge datum; the second is the resolved vertical offset the start-up
    // state carries.
    double rail_lateral_datum_meters{0.0};
    double rail_vertical_datum_meters{0.0};
    double rail_roll_radians{0.0};
    // The wheel profile's datum on the wheelset: how far out along the axle,
    // signed for the side, and how far down from the axle centre.
    double wheel_lateral_datum_meters{0.0};
    double nominal_rolling_radius_meters{0.0};
    // Whether a longitudinal grade in the vertical irregularity shortens the
    // nominal rolling radius by its cosine. Without it a pure grade manufactures
    // a spurious wheel/rail separation of order R0·(dz/ds)²/2. It is gated on
    // its own and not on whether the irregularity rates are used elsewhere.
    bool apply_pitch_correction{true};
};

// Places the nominal rail datum using the reference model's track excitation
// convention: rotate about track x, then translate +/- half the total gauge
// narrowing in track y. LAT/VER translations are supplied separately through
// TrackIrregularity. The rail laying cant gains roll_radians; the rotation
// uses the actual profile datum.
[[nodiscard]] WheelRailPoseConstants ApplyGaugeAndRollIrregularity(
    const WheelRailPoseConstants& nominal, WheelSide side,
    double gauge_narrowing_meters, double roll_radians);

class TrackIrregularityField;

// A rail section at its effective station. The same spatial placement is used for contact and
// drawing.
struct PlacedRailSection {
    WheelRailPoseConstants constants;
    double lateral{}, vertical{}, lateral_slope{}, vertical_slope{}, roll{};
    [[nodiscard]] Eigen::Vector3d OffsetInTrack() const;
    [[nodiscard]] Eigen::Matrix3d RotationIn(const Eigen::Matrix3d& reference_from_track) const;
};

[[nodiscard]] double RailAlignmentSlope(const TrackIrregularityField& field, WheelSide side,
                                        double station);
[[nodiscard]] PlacedRailSection PlaceRailSectionAtStation(const WheelRailPoseConstants& nominal,
                                                          WheelSide side,
                                                          const TrackIrregularityField* field,
                                                          double station);

// The wheelset's placement in the track frame at the station being evaluated.
// The roll and yaw are the first two of the roll-yaw-pitch resolution of the
// wheelset's attitude; the spin is not used and is not asked for.
struct WheelsetPlacement {
    double lateral_meters{0.0};
    double vertical_meters{0.0};
    double roll_radians{0.0};
    double yaw_radians{0.0};
};

// How far the rail departs from the line, at the station this wheel is over,
// and how fast that departure is changing as the wheel runs along.
//
// The two rates are per unit time, not per unit length: each is the spatial
// slope multiplied by the planar track-station rate. They are stored that way
// because that is how they are consumed — as the numerator of a ratio whose
// denominator is the same station rate — and forming the ratio from two rates
// keeps the sign of travel in one place instead of two.
struct TrackIrregularity {
    double lateral_meters{0.0};
    double vertical_meters{0.0};
    double lateral_rate_meters_per_second{0.0};
    double vertical_rate_meters_per_second{0.0};
};

// Everything the reduction reads that changes from step to step.
struct WheelRailPoseInput {
    WheelsetPlacement placement;
    // The planar track-station rate ds/dt. Its sign is the direction of travel
    // and it is load-bearing: see the note on reversal below. This is distinct
    // from the three-dimensional path speed consumed by the creepage law.
    double track_station_rate_meters_per_second{0.0};
    TrackIrregularity irregularity;
};

// The four numbers the contact geometry solves against.
struct ContactPoseScalars {
    double roll_radians{0.0};
    double yaw_radians{0.0};
    double lateral_offset_meters{0.0};
    // Positive upward: how far the wheel datum is raised above the rail datum.
    double vertical_raise_meters{0.0};
};

// The guarded slope ratio every angle in this module is formed through.
//
// Below the threshold on the denominator it returns exactly zero rather than
// letting `atan2` resolve a ratio that carries no information. Exposed because
// the station selection upstream must form its correction the same way, and a
// second copy of a threshold is a second thing to get wrong.
//
// The guard is on the denominator's magnitude only, deliberately. Running
// backwards — an arc rate below the negative threshold — with a numerator of
// exactly +0.0 gives `atan2(+0.0, negative) = +pi`, not zero. That is an IEEE
// fact, not an edge case in this code, and it is why a reversing caller cannot
// simply hold the irregularity at zero and expect the smooth-track limit.
[[nodiscard]] double SafeAtan2Ratio(double numerator, double denominator);

// Reduces the placement to the four scalars.
//
// Throws nothing and allocates nothing.
[[nodiscard]] ContactPoseScalars BuildContactPoseScalars(
    const WheelRailPoseConstants& constants, const WheelRailPoseInput& input);

}  // namespace orvd::wheel_rail_contact
