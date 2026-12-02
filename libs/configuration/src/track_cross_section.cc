#include "orvd/configuration/track_cross_section.h"

#include <utility>

#include "configuration_identifier_validation.h"
#include "orvd/configuration/load_profile_points.h"
#include "profile_points_json.h"
#include "track_cross_section_json.h"

namespace orvd::configuration {
namespace {
using namespace strict_json;

template <typename ReadProfile>
TrackCrossSection ReadSection(const Json& value, const std::string& path,
                              std::string_view profile_key, ReadProfile read_profile) {
    RequireExactKeys(value, path,
                     {profile_key, "track_gauge_meters", "gauge_measuring_depth_meters",
                      "pose_rail_cant_radians", "geometry_rail_cant_radians"});
    const auto profile_path = path + "." + std::string(profile_key);
    auto profile = read_profile(value.at(profile_key), profile_path);
    const auto number = [&](const char* key) {
        return RequireFiniteNumber(value.at(key), path + "." + key);
    };
    return {std::move(profile), number("track_gauge_meters"),
            number("gauge_measuring_depth_meters"), number("pose_rail_cant_radians"),
            number("geometry_rail_cant_radians")};
}
}  // namespace

void TrackCrossSection::RequireDatumProfile(std::string_view resolved_profile) const {
    internal::RequireMatchingLogicalIdentifier(
        resolved_profile, rail_profile.identifier(),
        "rail profile identifier for the resolved rail vertical datum", "track cross section");
}

TrackCrossSection LoadTrackCrossSectionFromJsonFile(const std::filesystem::path& file) {
    const auto value =
        strict_json::ParseStrictJson(strict_json::ReadWholeFile(file, "track cross section"));
    return ReadSection(
        value, "$", "rail_profile_path", [&](const auto& reference, const auto& path) {
            return LoadProfilePointsFromJsonFile(file.parent_path() /
                                                 strict_json::RequireString(reference, path));
        });
}

TrackCrossSection internal::DecodeTrackCrossSection(const Json& value, const std::string& path) {
    return ReadSection(value, path, "rail_profile", internal::DecodeProfilePoints);
}

Json internal::EncodeTrackCrossSection(const TrackCrossSection& section, const std::string& path) {
    Json value = {{"rail_profile", EncodeProfilePoints(section.rail_profile)},
                  {"track_gauge_meters", section.track_gauge_meters},
                  {"gauge_measuring_depth_meters", section.gauge_measuring_depth_meters},
                  {"pose_rail_cant_radians", section.pose_rail_cant_radians},
                  {"geometry_rail_cant_radians", section.geometry_rail_cant_radians}};
    strict_json::RequireFiniteJsonNumbers(value, path);
    return value;
}

}  // namespace orvd::configuration
