#pragma once

#include "orvd/track_geometry/track_geometry.h"
#include "orvd/wheel_rail_contact/track_irregularity_field.h"

namespace orvd::forces {

// The design interval can carry excitation. Its tangent extensions are nominal track.
[[nodiscard]] inline const wheel_rail_contact::TrackIrregularityField* IrregularityOnLineAt(
    const track_geometry::TrackGeometry& line,
    const wheel_rail_contact::TrackIrregularityField* field, double station) {
    return field && line.ClassifyTrackStation(station) ==
                        track_geometry::TrackStationRegion::kWithinDefinedInterval
               ? field
               : nullptr;
}

}  // namespace orvd::forces
