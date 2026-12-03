#include "orvd/configuration/resolve_track_irregularity_field.h"

#include <cmath>
#include <cstddef>
#include <memory>
#include <span>
#include <stdexcept>
#include <string_view>
#include <type_traits>
#include <utility>

#include "track_irregularity_package.h"

namespace orvd::configuration {
namespace {

template <typename>
inline constexpr bool kAlwaysFalse = false;

std::size_t StationGridIndex(
    const track_irregularity::TrackStationGridSpec& station_grid,
    double track_station_meters) {
    const long double coordinate =
        (static_cast<long double>(track_station_meters) -
         static_cast<long double>(station_grid.start_meters)) /
        static_cast<long double>(station_grid.spacing_meters);
    return static_cast<std::size_t>(std::round(coordinate));
}

template <typename GeneratedTrackIrregularity>
ResolvedTrackIrregularityField MakeResolvedGeneratedField(
    GeneratedTrackIrregularity generated,
    const track_irregularity::TrackStationGridSpec& station_grid,
    const track_irregularity::TrackIrregularityPlacementSpec& placement) {
    const std::size_t active_start_index =
        StationGridIndex(station_grid, placement.start_meters);
    const std::size_t active_end_index =
        StationGridIndex(station_grid, placement.end_meters);
    const std::size_t active_sample_count =
        active_end_index - active_start_index + 1;
    const std::span<const double> active_station_meters(
        generated.track_station_meters.begin() +
            static_cast<std::ptrdiff_t>(active_start_index),
        active_sample_count);
    const std::span<const double> active_lateral_meters(
        generated.lateral_displacement_meters.begin() +
            static_cast<std::ptrdiff_t>(active_start_index),
        active_sample_count);
    const std::span<const double> active_vertical_meters(
        generated.vertical_displacement_meters.begin() +
            static_cast<std::ptrdiff_t>(active_start_index),
        active_sample_count);
    auto field =
        std::make_unique<wheel_rail_contact::TrackIrregularityField>(
            active_station_meters, active_lateral_meters,
            active_station_meters, active_vertical_meters);
    GeneratedTrackIrregularityMetadata metadata{
        std::move(generated.metadata)};
    return ResolvedTrackIrregularityField{std::move(field), std::move(metadata)};
}

}  // namespace

ResolvedTrackIrregularityField ResolveTrackIrregularityField(const TrackIrregularityData& data) {
    return {std::make_unique<SpatialField>(data.MakeField()), std::nullopt};
}

ResolvedTrackIrregularityField ResolveTrackIrregularityField(
    const std::filesystem::path& data_root,
    const TrackIrregularityFieldSource& source) {
    return std::visit(
        [&data_root](const auto& selected) -> ResolvedTrackIrregularityField {
            using Source = std::decay_t<decltype(selected)>;
            if constexpr (std::is_same_v<
                              Source, FrozenTrackIrregularityFieldSource>) {
                return ResolveTrackIrregularityField(
                    ReadLibraryIrregularity(data_root, selected.track_irregularity_identifier));
            } else if constexpr (std::is_same_v<Source, ImportedTrackIrregularityFieldSource>) {
                return ResolveTrackIrregularityField(internal::ReadTrackIrregularityPackage(
                    selected.project_directory / selected.manifest_path));
            } else if constexpr (std::is_same_v<Source, GeneratedAarTrackIrregularityFieldSource>) {
                auto generated =
                    track_irregularity::GenerateAarTrackIrregularity(
                        selected.specification);
                return MakeResolvedGeneratedField(
                    std::move(generated),
                    selected.specification.station_grid,
                    selected.specification.placement);
            } else if constexpr (std::is_same_v<Source,
                                                GeneratedErriB176TrackIrregularityFieldSource>) {
                auto generated =
                    track_irregularity::GenerateErriB176TrackIrregularity(
                        selected.specification);
                return MakeResolvedGeneratedField(
                    std::move(generated),
                    selected.specification.station_grid,
                    selected.specification.placement);
            } else if constexpr (std::is_same_v<Source,
                                                GeneratedCompositeTrackIrregularityFieldSource>) {
                return MakeResolvedGeneratedField(
                    track_irregularity::GenerateCompositeTrackIrregularity(selected.specification),
                    selected.specification.station_grid,
                    selected.specification.placement);
            } else {
                static_assert(kAlwaysFalse<Source>,
                              "unsupported track-irregularity source");
            }
        },
        source);
}

}  // namespace orvd::configuration
