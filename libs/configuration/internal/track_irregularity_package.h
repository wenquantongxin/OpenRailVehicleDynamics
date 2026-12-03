#pragma once

#include "orvd/configuration/load_track_irregularity_field.h"

namespace orvd::configuration::internal {

[[nodiscard]] TrackIrregularityData ReadTrackIrregularityPackage(
    const std::filesystem::path& manifest, std::optional<std::string_view> expected = std::nullopt);

// Write the complete manifest and its series in the destination package.
void WriteTrackIrregularityPackage(const TrackIrregularityData& data,
                                   const std::filesystem::path& manifest);

}  // namespace orvd::configuration::internal
