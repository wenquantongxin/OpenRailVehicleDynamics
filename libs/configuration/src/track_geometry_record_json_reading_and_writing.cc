#include "track_geometry_record_json_reading_and_writing.h"

#include <cstddef>
#include <stdexcept>
#include <string>
#include <string_view>
#include <type_traits>
#include <utility>
#include <variant>
#include <vector>

#include "strict_json.h"

namespace orvd::configuration::internal {
namespace {

using strict_json::Json;
using strict_json::RequireArray;
using strict_json::RequireExactKeys;
using strict_json::RequireFiniteNumber;
using strict_json::RequireIndex;
using strict_json::RequireObject;
using strict_json::RequireString;
using strict_json::ThrowExpected;
using track_geometry::CircularVerticalCurveSegment;
using track_geometry::ConstantGradeSegment;
using track_geometry::ParabolicVerticalCurveSegment;
using track_geometry::TrackSeamTransition;
using track_geometry::TrackVerticalSegment;

struct ProfileFieldNames {
    std::string_view constant_value;
    std::string_view start_value;
    std::string_view end_value;
};

TrackScalarSegmentRecord ParseScalarSegment(const Json& value, const std::string& path,
                                            const ProfileFieldNames& fields) {
    RequireObject(value, path);
    if (!value.contains("shape")) {
        throw std::invalid_argument(path + ".shape is required");
    }
    const std::string shape = RequireString(value.at("shape"), path + ".shape");

    const auto finite = [&](std::string_view key) {
        return RequireFiniteNumber(value.at(std::string(key)), path + "." + std::string(key));
    };
    if (shape == "constant") {
        RequireExactKeys(value, path, {"shape", "length_meters", fields.constant_value});
        return ConstantScalarSegment{finite("length_meters"), finite(fields.constant_value)};
    }
    if (shape == "hermite_cubic_blend") {
        RequireExactKeys(value, path,
                         {"shape", "length_meters", fields.start_value, fields.end_value});
        return HermiteCubicBlendSegment{finite("length_meters"), finite(fields.start_value),
                                        finite(fields.end_value)};
    }
    ThrowExpected(path + ".shape", "'constant' or 'hermite_cubic_blend'");
}

std::vector<TrackSeamTransition> ParseSeamTransitions(const Json& value, const std::string& path) {
    RequireArray(value, path);
    std::vector<TrackSeamTransition> seams;
    seams.reserve(value.size());
    for (std::size_t index = 0; index < value.size(); ++index) {
        const auto seam_path = strict_json::ElementPath(path, index);
        const Json& seam_json = value[index];
        RequireExactKeys(seam_json, seam_path, {"preceding_segment_index", "window_length_meters"});
        seams.push_back(
            TrackSeamTransition{RequireIndex(seam_json.at("preceding_segment_index"),
                                             seam_path + ".preceding_segment_index"),
                                RequireFiniteNumber(seam_json.at("window_length_meters"),
                                                    seam_path + ".window_length_meters")});
    }
    return seams;
}

TrackVerticalSegment ParseVerticalSegment(const Json& value, const std::string& path) {
    RequireObject(value, path);
    if (!value.contains("shape")) {
        throw std::invalid_argument(path + ".shape is required");
    }
    const std::string shape = RequireString(value.at("shape"), path + ".shape");
    const auto finite = [&value, &path](std::string_view field) {
        return RequireFiniteNumber(value.at(std::string(field)), path + "." + std::string(field));
    };
    if (shape == "constant_grade") {
        RequireExactKeys(value, path, {"shape", "length_meters", "centerline_upward_grade"});
        return ConstantGradeSegment{finite("length_meters"), finite("centerline_upward_grade")};
    }
    if (shape == "parabolic_vertical_curve" || shape == "circular_vertical_curve") {
        RequireExactKeys(value, path,
                         {"shape", "length_meters", "start_centerline_upward_grade",
                          "end_centerline_upward_grade"});
        const double length = finite("length_meters");
        const double start = finite("start_centerline_upward_grade");
        const double end = finite("end_centerline_upward_grade");
        if (shape == "parabolic_vertical_curve") {
            return ParabolicVerticalCurveSegment{length, start, end};
        }
        return CircularVerticalCurveSegment{length, start, end};
    }
    ThrowExpected(path + ".shape",
                  "'constant_grade', 'parabolic_vertical_curve' or "
                  "'circular_vertical_curve'");
}

constexpr ProfileFieldNames kCurvatureFields{"curvature_radians_per_meter",
                                             "start_curvature_radians_per_meter",
                                             "end_curvature_radians_per_meter"};
constexpr ProfileFieldNames kSuperelevationFields{
    "superelevation_meters", "start_superelevation_meters", "end_superelevation_meters"};

template <class Segment, class ReadSegment>
TrackProfileRecord<Segment> ReadProfile(const Json& value, const std::string& path,
                                        ReadSegment read_segment) {
    RequireExactKeys(value, path, {"segments", "seam_transitions"});
    const Json& segments = value.at("segments");
    const std::string segments_path = path + ".segments";
    RequireArray(segments, segments_path);
    TrackProfileRecord<Segment> profile;
    profile.segments.reserve(segments.size());
    for (std::size_t index = 0; index < segments.size(); ++index) {
        profile.segments.push_back(
            read_segment(segments[index], strict_json::ElementPath(segments_path, index)));
    }
    profile.seam_transitions =
        ParseSeamTransitions(value.at("seam_transitions"), path + ".seam_transitions");
    return profile;
}

TrackProfileRecord<TrackScalarSegmentRecord> ReadScalarProfile(const Json& value,
                                                               const std::string& path,
                                                               const ProfileFieldNames& fields) {
    return ReadProfile<TrackScalarSegmentRecord>(
        value, path, [&fields](const Json& segment, const std::string& where) {
            return ParseScalarSegment(segment, where, fields);
        });
}

Json EncodeScalarSegment(const TrackScalarSegmentRecord& segment, const ProfileFieldNames& fields) {
    return std::visit(
        [&fields](const auto& value) -> Json {
            using Segment = std::decay_t<decltype(value)>;
            if constexpr (std::is_same_v<Segment, ConstantScalarSegment>) {
                return {{"shape", "constant"},
                        {"length_meters", value.length_meters},
                        {fields.constant_value, value.value}};
            } else {
                static_assert(std::is_same_v<Segment, HermiteCubicBlendSegment>);
                return {{"shape", "hermite_cubic_blend"},
                        {"length_meters", value.length_meters},
                        {fields.start_value, value.start_value},
                        {fields.end_value, value.end_value}};
            }
        },
        segment);
}

Json EncodeVerticalSegment(const TrackVerticalSegment& segment) {
    return std::visit(
        [](const auto& value) -> Json {
            using Segment = std::decay_t<decltype(value)>;
            if constexpr (std::is_same_v<Segment, ConstantGradeSegment>) {
                return {{"shape", "constant_grade"},
                        {"length_meters", value.length_meters},
                        {"centerline_upward_grade", value.centerline_upward_grade}};
            } else {
                constexpr bool parabolic = std::is_same_v<Segment, ParabolicVerticalCurveSegment>;
                static_assert(parabolic || std::is_same_v<Segment, CircularVerticalCurveSegment>);
                return {
                    {"shape", parabolic ? "parabolic_vertical_curve" : "circular_vertical_curve"},
                    {"length_meters", value.length_meters},
                    {"start_centerline_upward_grade", value.start_centerline_upward_grade},
                    {"end_centerline_upward_grade", value.end_centerline_upward_grade}};
            }
        },
        segment);
}

template <class Segment, class EncodeSegment>
Json EncodeProfile(const TrackProfileRecord<Segment>& profile, EncodeSegment encode_segment) {
    auto segments = Json::array();
    for (const auto& segment : profile.segments) {
        segments.push_back(encode_segment(segment));
    }
    auto seams = Json::array();
    for (const auto& seam : profile.seam_transitions) {
        seams.push_back({{"preceding_segment_index", seam.preceding_segment_index},
                         {"window_length_meters", seam.window_length_meters}});
    }
    return {{"segments", std::move(segments)}, {"seam_transitions", std::move(seams)}};
}

}  // namespace

TrackGeometryRecord DecodeTrackGeometryRecordFromJson(const Json& root, const std::string& path) {
    RequireExactKeys(root, path,
                     {"start_track_station_meters", "station_node_spacing_meters",
                      "superelevation_reference_baselength_meters", "curvature_profile",
                      "superelevation_profile", "vertical_profile"});
    return {RequireFiniteNumber(root.at("start_track_station_meters"),
                                path + ".start_track_station_meters"),
            RequireFiniteNumber(root.at("station_node_spacing_meters"),
                                path + ".station_node_spacing_meters"),
            RequireFiniteNumber(root.at("superelevation_reference_baselength_meters"),
                                path + ".superelevation_reference_baselength_meters"),
            ReadScalarProfile(root.at("curvature_profile"), path + ".curvature_profile",
                              kCurvatureFields),
            ReadScalarProfile(root.at("superelevation_profile"), path + ".superelevation_profile",
                              kSuperelevationFields),
            ReadProfile<TrackVerticalSegment>(root.at("vertical_profile"),
                                              path + ".vertical_profile", ParseVerticalSegment)};
}

Json EncodeTrackGeometryRecordToJson(const TrackGeometryRecord& record, const std::string& path) {
    const auto scalar_profile = [](const auto& profile, const ProfileFieldNames& fields) {
        return EncodeProfile(profile, [&fields](const auto& segment) {
            return EncodeScalarSegment(segment, fields);
        });
    };
    const Json document{
        {"start_track_station_meters", record.start_track_station_meters},
        {"station_node_spacing_meters", record.station_node_spacing_meters},
        {"superelevation_reference_baselength_meters",
         record.superelevation_reference_baselength_meters},
        {"curvature_profile", scalar_profile(record.curvature_profile, kCurvatureFields)},
        {"superelevation_profile",
         scalar_profile(record.superelevation_profile, kSuperelevationFields)},
        {"vertical_profile", EncodeProfile(record.vertical_profile, EncodeVerticalSegment)}};
    strict_json::RequireFiniteJsonNumbers(document, path);
    return document;
}

}  // namespace orvd::configuration::internal
