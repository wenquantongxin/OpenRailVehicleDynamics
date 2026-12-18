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

    // Contact settings and start-up records name the rail they were resolved on.
    void RequireRailProfile(std::string_view named_profile) const;

    bool operator==(const TrackCrossSection&) const = default;
};

// The library section references a profile file relative to its own directory.
[[nodiscard]] TrackCrossSection LoadTrackCrossSectionFromJsonFile(
    const std::filesystem::path& path);

}  // namespace orvd::configuration
