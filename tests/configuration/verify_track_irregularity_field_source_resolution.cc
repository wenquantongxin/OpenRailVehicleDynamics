#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <stdexcept>
#include <string>
#include <string_view>
#include <variant>

#include "orvd/configuration/load_track_irregularity_field.h"
#include "orvd/configuration/resolve_track_irregularity_field.h"
#include "orvd/track_irregularity/aar_track_irregularity_generator.h"
#include "orvd/track_irregularity/erri_b176_track_irregularity_generator.h"

namespace {

using orvd::configuration::FrozenTrackIrregularityFieldSource;
using orvd::configuration::GeneratedAarTrackIrregularityFieldSource;
using orvd::configuration::GeneratedErriB176TrackIrregularityFieldSource;
using orvd::configuration::LoadTrackIrregularityFieldFromDataRoot;
using orvd::configuration::ResolveTrackIrregularityField;
using orvd::configuration::TrackIrregularityFieldSource;
using orvd::track_irregularity::AarTrackClass;
using orvd::track_irregularity::AarTrackIrregularityGenerationSpec;
using orvd::track_irregularity::AarTrackIrregularityGenerationMetadata;
using orvd::track_irregularity::DeriveAarTrackIrregularityChannelSeeds;
using orvd::track_irregularity::DeriveErriB176TrackIrregularityChannelSeeds;
using orvd::track_irregularity::ErriB176TrackIrregularityGenerationMetadata;
using orvd::track_irregularity::ErriB176TrackIrregularityGenerationSpec;
using orvd::track_irregularity::ErriB176IrregularityLevel;
using orvd::track_irregularity::GenerateAarTrackIrregularity;
using orvd::track_irregularity::GenerateErriB176TrackIrregularity;

int failures = 0;

void Require(bool condition, std::string_view message) {
    if (!condition) {
        std::fprintf(stderr, "track-irregularity source resolution: %.*s\n",
                     static_cast<int>(message.size()), message.data());
        ++failures;
    }
}

AarTrackIrregularityGenerationSpec MakeGeneratedSpecification(
    std::uint64_t realization_seed) {
    return AarTrackIrregularityGenerationSpec{
        AarTrackClass::kAar5,
        {0.05, 0.25, 41},
        {0.0, 100.0, 0.1},
        {10.0, 90.0, 10.0, 10.0},
        realization_seed};
}

void CheckFrozenSource(const std::filesystem::path& data_root) {
    struct FrozenFixture {
        std::string_view identifier;
        std::array<double, 3> comparison_stations_meters;
    };
    constexpr std::array<FrozenFixture, 5> fixtures{{
        {"aar5_irregularity", {160.1, 450.0, 1099.9}},
        {"aar6_irregularity", {50.1, 150.0, 299.9}},
        {"erri_low_irregularity", {50.1, 250.0, 499.9}},
        {"aar5_lateral_vertical_irregularity", {160.1, 450.0, 1099.9}},
        {"aar6_lateral_vertical_irregularity", {50.1, 150.0, 299.9}},
    }};

    for (const FrozenFixture& fixture : fixtures) {
        const auto resolved = ResolveTrackIrregularityField(
            data_root,
            TrackIrregularityFieldSource{FrozenTrackIrregularityFieldSource{
                std::string(fixture.identifier)}});
        Require(resolved.field != nullptr &&
                    !resolved.generated_metadata.has_value(),
                "an authorized frozen source did not resolve unchanged");
        if (!resolved.field) {
            continue;
        }
        const auto directly_loaded = LoadTrackIrregularityFieldFromDataRoot(
            data_root, fixture.identifier);
        for (const double station : fixture.comparison_stations_meters) {
            Require(
                resolved.field->LateralDisplacementMeters(station) ==
                        directly_loaded.LateralDisplacementMeters(station) &&
                    resolved.field->VerticalDisplacementMeters(station) ==
                        directly_loaded.VerticalDisplacementMeters(station) &&
                    resolved.field->LateralSlopeMetersPerMeter(station) ==
                        directly_loaded.LateralSlopeMetersPerMeter(station) &&
                    resolved.field->VerticalSlopeMetersPerMeter(station) ==
                        directly_loaded.VerticalSlopeMetersPerMeter(station) &&
                    resolved.field->GaugeNarrowingMeters(station) ==
                        directly_loaded.GaugeNarrowingMeters(station) &&
                    resolved.field->RollRadians(station) ==
                        directly_loaded.RollRadians(station),
                "a frozen source transformed the strict loader field");
        }
    }

    bool rejected_unknown_identifier = false;
    try {
        static_cast<void>(ResolveTrackIrregularityField(
            data_root,
            TrackIrregularityFieldSource{FrozenTrackIrregularityFieldSource{
                "unlisted_irregularity"}}));
    } catch (const std::runtime_error& failure) {
        rejected_unknown_identifier =
            std::string_view(failure.what()).find("unlisted_irregularity.json") !=
            std::string_view::npos;
    }
    Require(rejected_unknown_identifier, "a missing library manifest did not name its file");
}

void CheckGeneratedAarSource() {
    constexpr std::uint64_t kRealizationSeed = 0x0123456789abcdefULL;
    const AarTrackIrregularityGenerationSpec specification =
        MakeGeneratedSpecification(kRealizationSeed);
    const auto resolved = ResolveTrackIrregularityField(
        {}, TrackIrregularityFieldSource{
                GeneratedAarTrackIrregularityFieldSource{specification}});
    Require(resolved.field != nullptr,
            "the generated source returned no field");
    Require(resolved.generated_metadata.has_value(),
            "the generated source omitted its metadata");
    if (!resolved.field || !resolved.generated_metadata) {
        return;
    }

    const auto expected_channel_seeds =
        DeriveAarTrackIrregularityChannelSeeds(kRealizationSeed);
    const auto* metadata =
        std::get_if<AarTrackIrregularityGenerationMetadata>(
            &*resolved.generated_metadata);
    Require(metadata != nullptr,
            "the generated AAR source returned the wrong metadata kind");
    if (!metadata) {
        return;
    }
    Require(metadata->specification.realization_seed == kRealizationSeed &&
                metadata->lateral.seed == expected_channel_seeds.lateral &&
                metadata->vertical.seed == expected_channel_seeds.vertical &&
                metadata->lateral.seed != metadata->vertical.seed,
            "the generated field did not retain its seed identity");

    for (const double station : {9.95, 9.999, 90.001, 90.05}) {
        Require(resolved.field->LateralDisplacementMeters(station) == 0.0 &&
                    resolved.field->VerticalDisplacementMeters(station) ==
                        0.0 &&
                    resolved.field->LateralSlopeMetersPerMeter(station) ==
                        0.0 &&
                    resolved.field->VerticalSlopeMetersPerMeter(station) ==
                        0.0,
                "a generated field was nonzero outside placement");
    }
    Require(resolved.field->LateralDisplacementMeters(10.0) == 0.0 &&
                resolved.field->VerticalDisplacementMeters(10.0) == 0.0 &&
                resolved.field->LateralDisplacementMeters(90.0) == 0.0 &&
                resolved.field->VerticalDisplacementMeters(90.0) == 0.0,
            "a generated field was nonzero at a placement endpoint");

    const auto generated = GenerateAarTrackIrregularity(specification);
    constexpr std::array<std::size_t, 2> kFadeProbeIndices{101, 899};
    constexpr double kSplineKnotToleranceMeters = 1.0e-15;
    for (const std::size_t sample_index : kFadeProbeIndices) {
        const double station =
            generated.track_station_meters[sample_index];
        Require(
            std::abs(resolved.field->LateralDisplacementMeters(station) -
                     generated.lateral_displacement_meters[sample_index]) <=
                    kSplineKnotToleranceMeters &&
                std::abs(resolved.field->VerticalDisplacementMeters(station) -
                         generated.vertical_displacement_meters[sample_index]) <=
                    kSplineKnotToleranceMeters,
            "the generated source did not preserve both placement fades");
    }

    const double lateral_midpoint =
        resolved.field->LateralDisplacementMeters(50.0);
    const double vertical_midpoint =
        resolved.field->VerticalDisplacementMeters(50.0);
    Require(std::isfinite(lateral_midpoint) &&
                std::isfinite(vertical_midpoint) &&
                (std::abs(lateral_midpoint) > 1.0e-12 ||
                 std::abs(vertical_midpoint) > 1.0e-12),
            "the generated field had no finite full-amplitude excitation");

    const auto repeated = ResolveTrackIrregularityField(
        {}, TrackIrregularityFieldSource{
                GeneratedAarTrackIrregularityFieldSource{specification}});
    Require(repeated.field->LateralDisplacementMeters(50.0) ==
                    lateral_midpoint &&
                repeated.field->VerticalDisplacementMeters(50.0) ==
                    vertical_midpoint,
            "the same specification and seed did not replay the field");

    const auto changed = ResolveTrackIrregularityField(
        {}, TrackIrregularityFieldSource{
                GeneratedAarTrackIrregularityFieldSource{
                    MakeGeneratedSpecification(kRealizationSeed + 1)}});
    Require(changed.field->LateralDisplacementMeters(50.0) !=
                    lateral_midpoint ||
                changed.field->VerticalDisplacementMeters(50.0) !=
                    vertical_midpoint,
            "a different realization seed repeated both channels");
}

void CheckGeneratedErriSource() {
    constexpr std::uint64_t kRealizationSeed = 0xfedcba9876543210ULL;
    const ErriB176TrackIrregularityGenerationSpec specification{
        ErriB176IrregularityLevel::kHigh,
        {0.01, 0.03, 9},
        {0.0, 100.0, 0.1},
        {10.0, 90.0, 10.0, 10.0},
        kRealizationSeed};
    const auto resolved = ResolveTrackIrregularityField(
        {}, TrackIrregularityFieldSource{
                GeneratedErriB176TrackIrregularityFieldSource{
                    specification}});
    Require(resolved.field != nullptr &&
                resolved.generated_metadata.has_value(),
            "the generated ERRI source returned no field or metadata");
    if (!resolved.field || !resolved.generated_metadata) {
        return;
    }

    const auto* metadata =
        std::get_if<ErriB176TrackIrregularityGenerationMetadata>(
            &*resolved.generated_metadata);
    Require(metadata != nullptr,
            "the generated ERRI source returned the wrong metadata kind");
    if (!metadata) {
        return;
    }
    const auto expected_channel_seeds =
        DeriveErriB176TrackIrregularityChannelSeeds(kRealizationSeed);
    Require(metadata->specification.irregularity_level ==
                    ErriB176IrregularityLevel::kHigh &&
                metadata->specification.realization_seed ==
                    kRealizationSeed &&
                metadata->lateral.seed == expected_channel_seeds.lateral &&
                metadata->vertical.seed == expected_channel_seeds.vertical,
            "the generated ERRI field lost its irregularity-level or seed "
            "identity");

    for (const double station : {9.95, 9.999, 90.001, 90.05}) {
        Require(resolved.field->LateralDisplacementMeters(station) == 0.0 &&
                    resolved.field->VerticalDisplacementMeters(station) ==
                        0.0 &&
                    resolved.field->LateralSlopeMetersPerMeter(station) ==
                        0.0 &&
                    resolved.field->VerticalSlopeMetersPerMeter(station) ==
                        0.0,
                "a generated ERRI field was nonzero outside placement");
    }

    const auto generated = GenerateErriB176TrackIrregularity(specification);
    constexpr std::array<std::size_t, 2> kFadeProbeIndices{101, 899};
    constexpr double kSplineKnotToleranceMeters = 1.0e-15;
    for (const std::size_t sample_index : kFadeProbeIndices) {
        const double station = generated.track_station_meters[sample_index];
        Require(
            std::abs(resolved.field->LateralDisplacementMeters(station) -
                     generated.lateral_displacement_meters[sample_index]) <=
                    kSplineKnotToleranceMeters &&
                std::abs(resolved.field->VerticalDisplacementMeters(station) -
                         generated.vertical_displacement_meters[sample_index]) <=
                    kSplineKnotToleranceMeters,
            "the generated ERRI source did not preserve both placement fades");
    }
}

void CheckCompositeSource() {
    using namespace orvd::track_irregularity;
    const CompositeTrackIrregularityGenerationSpec specification{
        {{AarTrackClass::kAar5, {0.05, 0.25, 41}},
         {ErriB176IrregularityLevel::kLow, {0.01, 0.25, 41}}},
        {{40.0, 60.0}}, {0.0, 100.0, 0.1}, {10.0, 90.0, 10.0, 10.0},
        9223372038880858309ULL};
    const auto combined = GenerateCompositeTrackIrregularity(specification);
    const auto aar = GenerateAarTrackIrregularity({AarTrackClass::kAar5,
        {0.05, 0.25, 41}, specification.station_grid, specification.placement,
        specification.realization_seed});
    const auto erri = GenerateErriB176TrackIrregularity({ErriB176IrregularityLevel::kLow,
        {0.01, 0.25, 41}, specification.station_grid, specification.placement,
        specification.realization_seed});
    const auto resolved = ResolveTrackIrregularityField({},
        orvd::configuration::GeneratedCompositeTrackIrregularityFieldSource{specification});
    for (const std::size_t index : {400U, 500U, 600U}) {
        const double station = combined.track_station_meters[index];
        const double weight = Smoothstep5((station - 40.0) / 20.0);
        const double expected = (1.0 - weight) * aar.lateral_displacement_meters[index] +
            weight * erri.lateral_displacement_meters[index];
        Require(std::abs(combined.lateral_displacement_meters[index] - expected) < 1.0e-15,
                "composite displacement differs from the weighted components");
        Require(std::abs(resolved.field->LateralDisplacementMeters(station) - expected) < 1.0e-15,
                "composite source changed a field knot");
    }
    const double station = 50.03;
    const double half_width = 1.0e-4;
    const double difference_slope =
        (resolved.field->LateralDisplacementMeters(station + half_width) -
         resolved.field->LateralDisplacementMeters(station - half_width)) / (2.0 * half_width);
    Require(std::abs(resolved.field->LateralSlopeMetersPerMeter(station) - difference_slope) < 1.0e-10,
            "composite slope is not the derivative of the combined field");
    const auto& metadata = std::get<CompositeTrackIrregularityGenerationMetadata>(
        *resolved.generated_metadata);
    Require(metadata.components.size() == 2 && metadata.intervals.size() == 3,
            "composite source lost component or interval metadata");
    for (const auto& component : metadata.components) {
        std::visit([&](const auto& value) {
            Require(value.specification.realization_seed == specification.realization_seed,
                    "composite source advanced a component seed");
        }, component);
    }
}

}  // namespace

int main(int argc, char* argv[]) {
    if (argc != 2) {
        std::fprintf(stderr, "usage: %s <ORVD data root>\n", argv[0]);
        return 2;
    }
    CheckFrozenSource(argv[1]);
    CheckGeneratedAarSource();
    CheckGeneratedErriSource();
    CheckCompositeSource();
    return failures == 0 ? 0 : 1;
}
