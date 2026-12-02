#pragma once

#include <string>

#include "orvd/configuration/track_geometry_record.h"
#include "strict_json.h"

namespace orvd::configuration::internal {

// Converts the declared fields, including finite records still being edited.
TrackGeometryRecord DecodeTrackGeometryRecordFromJson(const strict_json::Json& value,
                                                      const std::string& path);
strict_json::Json EncodeTrackGeometryRecordToJson(const TrackGeometryRecord& record,
                                                  const std::string& path);

}  // namespace orvd::configuration::internal
