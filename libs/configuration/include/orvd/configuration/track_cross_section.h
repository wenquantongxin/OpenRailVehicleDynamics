#pragma once

#include <filesystem>
#include <string_view>

#include "orvd/wheel_rail_contact/rail_gauge_datum.h"

namespace orvd::configuration {

// Both angles describe the same rail cant. They are stored separately only to preserve
// bit-for-bit results for existing sections until the two inputs are merged.
struct TrackCrossSection {
    wheel_rail_contact::ProfilePoints rail_profile;
    double track_gauge_meters{};
    double gauge_measuring_depth_meters{};
    double pose_rail_cant_radians{};
    double geometry_rail_cant_radians{};

    [[nodiscard]] wheel_rail_contact::LaidRailProfile LayRail(
        wheel_rail_contact::WheelSide side) const {
        return wheel_rail_contact::LayRailProfile(rail_profile, track_gauge_meters,
                                                  gauge_measuring_depth_meters,
                                                  pose_rail_cant_radians, side);
    }

    // A resolved vertical datum is tied to the rail profile it was determined with.
    void RequireDatumProfile(std::string_view resolved_profile) const;

    bool operator==(const TrackCrossSection&) const = default;
};

// The library section references a profile file relative to its own directory.
[[nodiscard]] TrackCrossSection LoadTrackCrossSectionFromJsonFile(
    const std::filesystem::path& path);

}  // namespace orvd::configuration
