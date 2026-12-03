#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <variant>
#include <vector>

#include "orvd/track_irregularity/track_irregularity_generation.h"

namespace orvd::wheel_rail_contact {
class TrackIrregularityField;
}

namespace orvd::vehicle_project {

struct LibraryIrregularity {
    std::string identifier;
    bool operator==(const LibraryIrregularity&) const = default;
};

struct ImportedIrregularity {
    std::filesystem::path manifest_path;  // Relative to the project file.
    bool operator==(const ImportedIrregularity&) const = default;
};

using track_irregularity::TrackIrregularitySpectrum;
struct SpectrumChoice {
    std::string_view word;
    TrackIrregularitySpectrum spectrum;
    std::string_view english, chinese;
};
inline constexpr std::array<SpectrumChoice, 4> kSpectrumChoices{
    {{"aar5", track_irregularity::AarTrackClass::kAar5, "AAR5", "AAR5"},
     {"aar6", track_irregularity::AarTrackClass::kAar6, "AAR6", "AAR6"},
     {"erri_b176_low", track_irregularity::ErriB176IrregularityLevel::kLow, "ERRI B176 low",
      "ERRI B176 低干扰"},
     {"erri_b176_high", track_irregularity::ErriB176IrregularityLevel::kHigh, "ERRI B176 high",
      "ERRI B176 高干扰"}}};

[[nodiscard]] TrackIrregularitySpectrum SpectrumFromWord(std::string_view word,
                                                         std::string_view path = "spectrum");
[[nodiscard]] const SpectrumChoice& ChoiceForSpectrum(TrackIrregularitySpectrum spectrum);
[[nodiscard]] std::uint64_t ParseRealizationSeed(std::string_view decimal,
                                                 std::string_view path = "realization_seed");

[[nodiscard]] std::optional<std::string> SpectrumPropertyForParameter(std::string_view parameter);

struct ProjectSpectrumComponent {
    TrackIrregularitySpectrum spectrum;
    double minimum_wavelength_meters{}, maximum_wavelength_meters{};
    std::size_t frequency_count{};
    bool operator==(const ProjectSpectrumComponent&) const = default;
};

struct ProjectSpectrum {
    track_irregularity::TrackStationGridSpec station_grid;
    track_irregularity::TrackIrregularityPlacementSpec placement;
    std::uint64_t realization_seed{};
    std::vector<ProjectSpectrumComponent> components;
    std::vector<track_irregularity::TrackIrregularitySpatialTransition> transitions;
    bool operator==(const ProjectSpectrum&) const = default;
};
using ProjectIrregularity =
    std::variant<std::monostate, LibraryIrregularity, ImportedIrregularity, ProjectSpectrum>;

[[nodiscard]] std::vector<track_irregularity::GenerationParameterWarning>
CollectProjectSpectrumWarnings(const ProjectSpectrum& spectrum);

// Resolve the selected source at the saved project location for drawing or assembly.
[[nodiscard]] std::shared_ptr<const wheel_rail_contact::TrackIrregularityField>
ResolveProjectIrregularity(const ProjectIrregularity& source,
                           const std::filesystem::path& data_root,
                           const std::filesystem::path& project_directory);

}  // namespace orvd::vehicle_project
