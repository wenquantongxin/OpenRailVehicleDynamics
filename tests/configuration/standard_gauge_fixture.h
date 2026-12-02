#pragma once

#include "orvd/configuration/track_cross_section.h"

namespace orvd::test {

inline constexpr char kStandardGaugeCrossSectionPath[] =
    "track_library/cross_sections/standard_gauge.json";

inline configuration::TrackCrossSection LoadStandardGaugeCrossSection(
    const std::filesystem::path& root) {
    return configuration::LoadTrackCrossSectionFromJsonFile(root / kStandardGaugeCrossSectionPath);
}

}  // namespace orvd::test
