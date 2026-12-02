#pragma once

#include "orvd/configuration/load_track_irregularity_field.h"

namespace orvd::configuration::internal {

inline constexpr char kProjectImportsDirectory[] = "imports";
[[nodiscard]] std::filesystem::path ImportedManifestReference(std::string_view reference);
[[nodiscard]] std::filesystem::path ProjectImportsDirectory(
    const std::filesystem::path& project_directory);
[[nodiscard]] TrackIrregularityData ReadImportedIrregularity(
    const std::filesystem::path& project_directory, const std::filesystem::path& reference);

// Write validated records into a new, unpublished package. A copy leaves unreadable inputs missing.
void WriteTrackIrregularityPackage(const TrackIrregularityData& data,
                                   const std::filesystem::path& manifest);
void CopyTrackIrregularityPackage(const std::filesystem::path& project_directory,
                                  const std::filesystem::path& reference,
                                  const std::filesystem::path& target);

}  // namespace orvd::configuration::internal
