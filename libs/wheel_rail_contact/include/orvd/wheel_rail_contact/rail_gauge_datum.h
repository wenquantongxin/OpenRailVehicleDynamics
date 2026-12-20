#pragma once

#include <stdexcept>
#include <string>
#include <vector>

#include "orvd/wheel_rail_contact/profile_points.h"

// The gauge is the clearance between the innermost points of the laid rail
// heads from their crowns down to the measuring depth. Both coordinates of
// the rail profile are natural splines in cumulative chord length.

namespace orvd::wheel_rail_contact {

struct RailGaugeDatum {
    // The distance from the gauge face to the rail profile's own origin, always
    // positive. It is the amount by which the rail sits further out than the
    // half-gauge.
    double gauge_face_offset_meters{0.0};
    // The lateral position of the rail profile's origin in the track frame,
    // signed: positive for the right rail, negative for the left.
    double lateral_datum_meters{0.0};
    // The rail's roll about the track's forward axis, signed for the side. The
    // right rail leans toward the track centre under a positive cant, which is
    // a negative roll about the forward axis with the lateral axis pointing
    // right and the vertical axis pointing down.
    double roll_radians{0.0};
};

enum class RailGaugeField { kProfile, kGauge, kMeasuringDepth, kCant };

class RailGaugeError : public std::invalid_argument {
  public:
    RailGaugeError(RailGaugeField field, const std::string& detail)
        : std::invalid_argument("rail gauge datum: " + detail), field(field) {}
    RailGaugeField field;
};

// Gauge measurement uses the same side-resolved profile as contact geometry: the left rail
// is the mirror of the authored right rail. The columns are rolled about the profile origin.
struct LaidRailProfile {
    RailGaugeDatum datum;
    std::vector<double> rolled_lateral_meters;
    std::vector<double> rolled_vertical_meters;
};

[[nodiscard]] LaidRailProfile LayRailProfile(const ProfilePoints& rail_profile,
                                             double track_gauge_meters,
                                             double gauge_measuring_depth_meters,
                                             double rail_cant_radians, WheelSide side);

// Derives the datum for one rail of a pair.
//
// `rail_cant_radians` is the magnitude of the laying cant; the sign each rail
// carries is derived here so that the two rails cannot be given inconsistent
// signs by two different callers.
//
// Throws std::invalid_argument when the profile is not a rail profile, when the
// gauge or the measuring depth is not finite and positive, or when the profile
// never reaches the measuring depth — a profile too shallow to have a gauge
// face cannot be laid to a gauge.
[[nodiscard]] RailGaugeDatum ComputeRailGaugeDatum(
    const ProfilePoints& rail_profile, double track_gauge_meters,
    double gauge_measuring_depth_meters, double rail_cant_radians,
    WheelSide side);

}  // namespace orvd::wheel_rail_contact
