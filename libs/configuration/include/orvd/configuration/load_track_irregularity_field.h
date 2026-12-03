#pragma once

#include <array>
#include <filesystem>
#include <functional>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "orvd/wheel_rail_contact/track_irregularity_field.h"

namespace orvd::configuration {

// The manifest assigns a physical channel to each independent station series.
using SpatialField = wheel_rail_contact::TrackIrregularityField;
enum class IrregularityComponent { kLateral, kVertical, kGauge, kRoll };
struct IrregularityChannel {
    IrregularityComponent component;
    std::string_view name, unit, manifest_key, value_key;
    bool required;
    const wheel_rail_contact::NaturalCubicSpline* SpatialField::Splines::* spline;
};
inline constexpr std::array<IrregularityChannel, 4> kIrregularityChannels{
    {{IrregularityComponent::kLateral, "lateral", "m", "lateral_series_identifier",
      "displacement_meters", true, &SpatialField::Splines::lateral},
     {IrregularityComponent::kVertical, "vertical", "m", "vertical_series_identifier",
      "displacement_meters", true, &SpatialField::Splines::vertical},
     {IrregularityComponent::kGauge, "gauge", "m", "gauge_series_identifier", "displacement_meters",
      false, &SpatialField::Splines::gauge},
     {IrregularityComponent::kRoll, "roll", "rad", "roll_series_identifier", "angle_radians", false,
      &SpatialField::Splines::roll}}};

struct IrregularitySeries {
    std::string identifier;
    std::vector<double> stations{}, values{};
    bool operator==(const IrregularitySeries&) const = default;
};

struct TrackIrregularityData {
    std::string identifier;
    std::array<IrregularitySeries, 4> channels{};
    [[nodiscard]] SpatialField MakeField() const;
    bool operator==(const TrackIrregularityData&) const = default;
};

// A failed channel read identifies the physical channel and keeps its exception category.
struct IrregularityChannelLocation {
    IrregularityComponent channel;
};

[[nodiscard]] std::filesystem::path TrackIrregularityLibrary(
    const std::filesystem::path& data_root);
[[nodiscard]] TrackIrregularityData ReadLibraryIrregularity(const std::filesystem::path& data_root,
                                                            std::string_view identifier);
[[nodiscard]] TrackIrregularityData DecodeTrackIrregularityData(
    const std::string& manifest, const std::function<std::string(const std::string&)>& read_series);

struct DelimitedSeriesMapping {
    std::string filename, text, station_column, value_column;
};
[[nodiscard]] TrackIrregularityData ImportDelimitedTrackIrregularity(
    std::string identifier, const std::array<std::optional<DelimitedSeriesMapping>, 4>& mapping);

// Loads one immutable track-irregularity field from the explicit data root and
// logical field identifier supplied by the caller.
//
// The field manifest is read from
//
//   <data_root>/track_library/irregularities/<field_identifier>.json
//
// and names one lateral and one vertical series, with optional gauge and roll
// series. Omitted gauge/roll channels are zero. Each series is read from
//
//   <data_root>/track_library/irregularities/series/<series_identifier>.json
//
// Library entries may link to shared storage. Each series has an independent
// finite, strictly increasing station grid; manifest keys assign channel roles.
//
// Lateral, vertical and gauge use displacement_meters; positive gauge narrows
// the track. Roll uses angle_radians; positive roll lowers the right rail.
// Documents use the common strict JSON rules. The returned value owns its splines.
//
// Throws std::runtime_error when a required file cannot be read. Throws
// std::invalid_argument for every other refusal, including an invalid or
// mismatched identifier, an unsupported coordinate frame, malformed parallel
// arrays, and the numeric-domain errors reported by TrackIrregularityField.
[[nodiscard]] wheel_rail_contact::TrackIrregularityField
LoadTrackIrregularityFieldFromDataRoot(
    const std::filesystem::path& data_root,
    std::string_view track_irregularity_identifier);

}  // namespace orvd::configuration
