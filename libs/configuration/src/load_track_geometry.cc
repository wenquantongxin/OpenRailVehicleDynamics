#include "orvd/configuration/load_track_geometry.h"

#include "strict_json.h"
#include "track_geometry_record_json_reading_and_writing.h"

namespace orvd::configuration {

TrackGeometryRecord LoadTrackGeometryRecordFromJsonFile(
    const std::filesystem::path& configuration_path) {
    const auto document =
        strict_json::ReadWholeFile(configuration_path, "track geometry configuration");
    return internal::DecodeTrackGeometryRecordFromJson(strict_json::ParseStrictJson(document), "$");
}

track_geometry::TrackGeometry LoadTrackGeometryFromJsonFile(
    const std::filesystem::path& configuration_path) {
    return BuildTrackGeometry(LoadTrackGeometryRecordFromJsonFile(configuration_path));
}

}  // namespace orvd::configuration
