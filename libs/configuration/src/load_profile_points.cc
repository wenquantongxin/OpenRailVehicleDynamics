#include "orvd/configuration/load_profile_points.h"

#include <cstddef>
#include <fstream>
#include <string>
#include <string_view>
#include <vector>

#include "profile_points_json.h"

namespace orvd::configuration {
namespace {

using strict_json::ElementPath;
using strict_json::Json;
using strict_json::ParseStrictJson;
using strict_json::ReadWholeFile;
using strict_json::RequireArray;
using strict_json::RequireExactKeys;
using strict_json::RequireFiniteNumber;
using strict_json::RequireIdentifier;
using strict_json::RequireString;
using strict_json::ThrowExpected;

constexpr std::string_view kProfileFrame = "lateral_right_vertical_down";
constexpr std::string_view kProfileUnit = "meter";

wheel_rail_contact::ProfileRole RequireProfileRole(const Json& value,
                                                   const std::string& path) {
    const std::string role = RequireString(value, path);
    if (role == "wheel") {
        return wheel_rail_contact::ProfileRole::kWheel;
    }
    if (role == "rail") {
        return wheel_rail_contact::ProfileRole::kRail;
    }
    ThrowExpected(path, "either 'wheel' or 'rail'");
}

std::vector<double> RequireCoordinateColumn(const Json& root, const std::string& key,
                                            const std::string& object_path) {
    const std::string path = object_path + "." + key;
    const Json& array = root.at(key);
    RequireArray(array, path);
    std::vector<double> column;
    column.reserve(array.size());
    for (std::size_t index = 0; index < array.size(); ++index) {
        column.push_back(
            RequireFiniteNumber(array[index], ElementPath(path, index)));
    }
    return column;
}

}  // namespace

wheel_rail_contact::ProfilePoints internal::DecodeProfilePoints(const Json& root,
                                                                const std::string& path) {
    RequireExactKeys(root, path,
                     {"profile_identifier", "profile_role", "coordinate_frame", "length_unit",
                      "lateral_meters", "vertical_meters"});

    // The frame and the unit are stated so that a reader of the file knows what
    // its numbers mean, and are checked rather than merely recorded so that a
    // file stating something this loader does not implement is refused instead
    // of being read as if it had said the admitted thing.
    const std::string frame =
        RequireString(root.at("coordinate_frame"), path + ".coordinate_frame");
    if (frame != kProfileFrame) {
        ThrowExpected(path + ".coordinate_frame",
                      "'lateral_right_vertical_down', the only convention this "
                      "loader implements");
    }
    const std::string unit = RequireString(root.at("length_unit"), path + ".length_unit");
    if (unit != kProfileUnit) {
        ThrowExpected(path + ".length_unit",
                      "'meter'; a profile is converted to metres when it is "
                      "written, not when it is read");
    }

    std::string identifier = RequireIdentifier(root.at("profile_identifier"),
                                               path + ".profile_identifier", "profile identifier");
    const wheel_rail_contact::ProfileRole role =
        RequireProfileRole(root.at("profile_role"), path + ".profile_role");

    std::vector<double> lateral = RequireCoordinateColumn(root, "lateral_meters", path);
    std::vector<double> vertical = RequireCoordinateColumn(root, "vertical_meters", path);

    return wheel_rail_contact::ProfilePoints::FromAuthoredOrder(
        role, std::move(identifier), std::move(lateral), std::move(vertical));
}

Json internal::EncodeProfilePoints(const wheel_rail_contact::ProfilePoints& profile) {
    return {{"profile_identifier", profile.identifier()},
            {"profile_role",
             profile.role() == wheel_rail_contact::ProfileRole::kRail ? "rail" : "wheel"},
            {"coordinate_frame", kProfileFrame},
            {"length_unit", kProfileUnit},
            {"lateral_meters", profile.authored_lateral_meters()},
            {"vertical_meters", profile.authored_vertical_meters()}};
}

wheel_rail_contact::ProfilePoints LoadProfilePointsFromJsonFile(
    const std::filesystem::path& configuration_path) {
    return internal::DecodeProfilePoints(
        ParseStrictJson(ReadWholeFile(configuration_path, "profile")), "$");
}

void WriteProfilePointsToJsonFile(const std::filesystem::path& path,
                                  const wheel_rail_contact::ProfilePoints& profile) {
    std::ofstream output(path, std::ios::binary | std::ios::trunc);
    if (!output) {
        throw std::runtime_error("profile record '" + path.string() +
                                 "' cannot be opened for writing");
    }
    output << internal::EncodeProfilePoints(profile).dump(2) << '\n';
    output.close();
    if (!output) {
        throw std::runtime_error("profile record '" + path.string() +
                                 "' could not be written to its end");
    }
}

}  // namespace orvd::configuration
