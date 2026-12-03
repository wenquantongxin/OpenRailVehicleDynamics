#include "orvd/vehicle_project/project_irregularity.h"

#include <algorithm>
#include <charconv>
#include <stdexcept>

#include "orvd/configuration/resolve_track_irregularity_field.h"

namespace orvd::vehicle_project {
TrackIrregularitySpectrum SpectrumFromWord(std::string_view word, std::string_view path) {
    const auto choice = std::ranges::find(kSpectrumChoices, word, &SpectrumChoice::word);
    if (choice == kSpectrumChoices.end())
        throw std::invalid_argument(std::string(path) + ": unknown irregularity spectrum '" +
                                    std::string(word) + "'");
    return choice->spectrum;
}

const SpectrumChoice& ChoiceForSpectrum(TrackIrregularitySpectrum spectrum) {
    return *std::ranges::find(kSpectrumChoices, spectrum, &SpectrumChoice::spectrum);
}

std::uint64_t ParseRealizationSeed(std::string_view decimal, std::string_view path) {
    std::uint64_t seed;
    const auto [end, error] =
        std::from_chars(decimal.data(), decimal.data() + decimal.size(), seed);
    if (error != std::errc{} || end != decimal.data() + decimal.size())
        throw std::invalid_argument(std::string(path) +
                                    " must be an unsigned 64-bit decimal integer");
    return seed;
}

namespace {
using FrequencyGrid = track_irregularity::SpatialFrequencyGridSpec;
struct FrequencyParameter {
    std::string_view kernel;
    std::string_view property;
    double FrequencyGrid::* frequency;
    double ProjectSpectrumComponent::* wavelength;
};
constexpr FrequencyParameter frequency_parameters[] = {
    {"minimum_cycles_per_meter", "maximum_wavelength_meters",
     &FrequencyGrid::minimum_cycles_per_meter,
     &ProjectSpectrumComponent::maximum_wavelength_meters},
    {"maximum_cycles_per_meter", "minimum_wavelength_meters",
     &FrequencyGrid::maximum_cycles_per_meter,
     &ProjectSpectrumComponent::minimum_wavelength_meters},
};
FrequencyGrid FrequenciesOf(const ProjectSpectrumComponent& component) {
    FrequencyGrid band{.frequency_count = component.frequency_count};
    for (const auto& parameter : frequency_parameters)
        band.*parameter.frequency = 1.0 / (component.*parameter.wavelength);
    return band;
}

track_irregularity::CompositeTrackIrregularityGenerationSpec GenerationSpecOf(
    const ProjectSpectrum& spectrum) {
    track_irregularity::CompositeTrackIrregularityGenerationSpec spec{{},
                                                                      spectrum.transitions,
                                                                      spectrum.station_grid,
                                                                      spectrum.placement,
                                                                      spectrum.realization_seed};
    for (const auto& component : spectrum.components)
        spec.components.push_back({component.spectrum, FrequenciesOf(component)});
    return spec;
}
}  // namespace

std::vector<track_irregularity::GenerationParameterWarning> CollectProjectSpectrumWarnings(
    const ProjectSpectrum& spectrum) {
    return track_irregularity::CollectSpectrumWarnings(GenerationSpecOf(spectrum));
}

std::optional<std::string> SpectrumPropertyForParameter(std::string_view parameter) {
    if (parameter.empty())
        return std::nullopt;
    for (const auto& frequency : frequency_parameters)
        if (parameter == frequency.kernel)
            return std::string(frequency.property);
    return std::string(parameter);
}

std::shared_ptr<const wheel_rail_contact::TrackIrregularityField> ResolveProjectIrregularity(
    const ProjectIrregularity& source, const std::filesystem::path& data_root,
    const std::filesystem::path& project_directory) {
    using namespace configuration;
    if (const auto* library = std::get_if<LibraryIrregularity>(&source))
        return ResolveTrackIrregularityField(
                   data_root, FrozenTrackIrregularityFieldSource{library->identifier})
            .field;
    if (const auto* imported = std::get_if<ImportedIrregularity>(&source))
        return ResolveTrackIrregularityField(
                   data_root,
                   ImportedTrackIrregularityFieldSource{project_directory, imported->manifest_path})
            .field;
    if (const auto* spectrum = std::get_if<ProjectSpectrum>(&source))
        return ResolveTrackIrregularityField(
                   data_root,
                   GeneratedCompositeTrackIrregularityFieldSource{GenerationSpecOf(*spectrum)})
            .field;
    return {};
}
}  // namespace orvd::vehicle_project
