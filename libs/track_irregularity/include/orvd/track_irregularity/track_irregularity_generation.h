#pragma once

/// @file
/// Common types and placement functions for finite station-domain
/// track-irregularity realizations.

#include <cstddef>
#include <cstdint>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <variant>

namespace orvd::track_irregularity {

inline constexpr std::string_view kTrackIrregularityPhaseGeneratorAlgorithm =
    "mt19937_64-u53-phase";
inline constexpr std::string_view
    kTrackIrregularityChannelSeedDerivationAlgorithm =
        "splitmix64-domain-separated-channel-seeds";
inline constexpr std::string_view kTrackIrregularityFrequencyGridAlgorithm =
    "linear-inclusive-uniform-delta";
inline constexpr std::string_view kTrackPlacementWindowAlgorithm =
    "smoothstep5";
inline constexpr std::string_view kTrackIrregularityCoordinateFrame =
    "track_lateral_right_vertical_down";
inline constexpr std::string_view kTrackIrregularityDisplacementUnit =
    "meter";
inline constexpr std::string_view kTrackIrregularityFrequencyVariable =
    "cycles_per_meter";
inline constexpr std::string_view kTrackIrregularityPsdSidedness =
    "one_sided";

enum class AarTrackClass {
    kAar5,
    kAar6,
};

/// QCH Low/High irregularity-amplitude level. `kHigh` denotes the larger PSD,
/// not a smoother, higher-quality track.
enum class ErriB176IrregularityLevel {
    kLow,
    kHigh,
};

using TrackIrregularitySpectrum = std::variant<AarTrackClass, ErriB176IrregularityLevel>;
/// Transition from component i to i+1. Endpoints need not be grid knots.
struct TrackIrregularitySpatialTransition {
    double start_meters{0.0};
    double end_meters{0.0};
    bool operator==(const TrackIrregularitySpatialTransition&) const = default;
};

enum class GenerationParameterGroup { kCommon, kComponent, kTransition };

// A rule on shared sampling parameters or on one row of a composite spectrum.
struct GenerationParameterLocation {
    GenerationParameterGroup group;
    std::string field;
    std::optional<std::size_t> index{};
};

struct GenerationParameterError : std::invalid_argument, GenerationParameterLocation {
    GenerationParameterError(std::string reason, GenerationParameterGroup group,
                             std::string_view field, std::optional<std::size_t> index = {})
        : std::invalid_argument(reason),
          GenerationParameterLocation{group, std::string(field), index} {}
};

struct GenerationParameterWarning : GenerationParameterLocation {
    std::string reason;
};

enum class TrackIrregularityDirection {
    kLateral,
    kVertical,
};

/// Inclusive, equidistant positive spatial-frequency grid.
struct SpatialFrequencyGridSpec {
    double minimum_cycles_per_meter{0.0};
    double maximum_cycles_per_meter{0.0};
    std::size_t frequency_count{0};
};

/// Reports a recurrence of relative harmonic phases inside the active interval
/// of a validated frequency grid, including any fade or transition.
[[nodiscard]] std::optional<GenerationParameterWarning> HarmonicPhaseRecurrenceWarning(
    const SpatialFrequencyGridSpec& grid, double active_start_meters, double active_end_meters);

/// Uniform output grid. Both stated endpoints are samples.
struct TrackStationGridSpec {
    double start_meters{0.0};
    double end_meters{0.0};
    double spacing_meters{0.0};
    bool operator==(const TrackStationGridSpec&) const = default;
};

/// Finite activation interval and its independently configurable end windows.
///
/// The four stations `start`, `start + fade_in`, `end - fade_out` and `end`
/// must be knots of the output station grid. Both fade lengths are positive;
/// they may meet at one full-amplitude knot but may not overlap.
struct TrackIrregularityPlacementSpec {
    double start_meters{0.0};
    double end_meters{0.0};
    double fade_in_length_meters{0.0};
    double fade_out_length_meters{0.0};
    bool operator==(const TrackIrregularityPlacementSpec&) const = default;
};

/// Domain-separated channel seeds deterministically derived from one
/// realization identity. The two values are different for every root seed.
struct TrackIrregularityChannelSeeds {
    std::uint64_t lateral{0};
    std::uint64_t vertical{0};
};

struct TrackIrregularitySampleStatistics {
    std::size_t sample_count{0};
    double mean_meters{0.0};
    double root_mean_square_meters{0.0};
    double absolute_peak_meters{0.0};
};

/// Fifth-order unit step, clamped to zero below 0 and one above 1.
[[nodiscard]] double Smoothstep5(double unit_interval) noexcept;

/// Evaluates the validated finite placement envelope at one track station.
[[nodiscard]] double TrackIrregularityPlacementWeight(
    const TrackIrregularityPlacementSpec& placement,
    double track_station_meters);

}  // namespace orvd::track_irregularity
