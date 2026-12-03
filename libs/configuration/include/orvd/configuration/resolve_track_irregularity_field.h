#pragma once

#include <filesystem>
#include <memory>
#include <optional>
#include <string>
#include <variant>

#include "orvd/configuration/load_track_irregularity_field.h"
#include "orvd/track_irregularity/aar_track_irregularity_generator.h"
#include "orvd/track_irregularity/composite_track_irregularity_generator.h"
#include "orvd/track_irregularity/erri_b176_track_irregularity_generator.h"
#include "orvd/wheel_rail_contact/track_irregularity_field.h"

namespace orvd::configuration {

/// A library manifest below the explicit data root. Its series already include their station
/// placement.
struct FrozenTrackIrregularityFieldSource {
    std::string track_irregularity_identifier;
};

struct ImportedTrackIrregularityFieldSource {
    std::filesystem::path project_directory, manifest_path;
};

/// Selects one newly generated, finite AAR PSD realization.
struct GeneratedAarTrackIrregularityFieldSource {
    track_irregularity::AarTrackIrregularityGenerationSpec specification;
};

/// Selects one newly generated, finite ERRI B176 PSD realization.
struct GeneratedErriB176TrackIrregularityFieldSource {
    track_irregularity::ErriB176TrackIrregularityGenerationSpec specification;
};

struct GeneratedCompositeTrackIrregularityFieldSource {
    track_irregularity::CompositeTrackIrregularityGenerationSpec specification;
};

/// A selected library dataset, imported package or explicit spectrum realization.
using TrackIrregularityFieldSource =
    std::variant<FrozenTrackIrregularityFieldSource, ImportedTrackIrregularityFieldSource,
                 GeneratedAarTrackIrregularityFieldSource,
                 GeneratedErriB176TrackIrregularityFieldSource,
                 GeneratedCompositeTrackIrregularityFieldSource>;

using GeneratedTrackIrregularityMetadata = std::variant<
    track_irregularity::AarTrackIrregularityGenerationMetadata,
    track_irregularity::ErriB176TrackIrregularityGenerationMetadata,
    track_irregularity::CompositeTrackIrregularityGenerationMetadata>;

/// One field ready for either vehicle assembly, plus generation identity when
/// the selected source was a PSD realization. Frozen fields have no generated
/// metadata because their manifest and point series remain their identity.
struct ResolvedTrackIrregularityField {
    std::unique_ptr<wheel_rail_contact::TrackIrregularityField> field;
    std::optional<GeneratedTrackIrregularityMetadata> generated_metadata;
};

// An imported package can also be used before its first save.
[[nodiscard]] ResolvedTrackIrregularityField ResolveTrackIrregularityField(
    const TrackIrregularityData& data);

/// Resolves exactly one source before vehicle assembly.
///
/// Library sources use `data_root`, imported manifests use the project directory. Both use the
/// strict manifest loader. Generated sources do no file I/O and use only their explicit
/// specification and seeds. A generated station series is cropped to its two
/// placement boundary knots before spline construction, so the field wrapper
/// provides exact zero displacement and slope outside the active domain.
/// Both paths return the same immutable field type consumed by the IRW and
/// GZ18 scenario factories.
[[nodiscard]] ResolvedTrackIrregularityField ResolveTrackIrregularityField(
    const std::filesystem::path& data_root,
    const TrackIrregularityFieldSource& source);

}  // namespace orvd::configuration
