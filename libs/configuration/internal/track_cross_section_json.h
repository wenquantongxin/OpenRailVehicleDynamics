#pragma once

#include "orvd/configuration/track_cross_section.h"
#include "strict_json.h"

namespace orvd::configuration::internal {

TrackCrossSection DecodeTrackCrossSection(const strict_json::Json& value, const std::string& path);
strict_json::Json EncodeTrackCrossSection(const TrackCrossSection& section,
                                          const std::string& path);

}  // namespace orvd::configuration::internal
