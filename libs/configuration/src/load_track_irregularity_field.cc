#include "orvd/configuration/load_track_irregularity_field.h"

#include <algorithm>
#include <cstddef>
#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "orvd/configuration/resolve_track_irregularity_field.h"
#include "strict_json.h"
#include "track_irregularity_package.h"

namespace orvd::configuration {
namespace fs = std::filesystem;
namespace {

using strict_json::ElementPath;
using strict_json::Json;
using strict_json::ParseStrictJsonObject;
using strict_json::ReadWholeFile;
using strict_json::RequireArray;
using strict_json::RequireFiniteNumber;
using strict_json::RequireIdentifier;
using strict_json::RequireString;
using strict_json::SourceText;
using strict_json::ThrowExpected;

constexpr std::string_view kCoordinateFrame =
    "track_lateral_right_vertical_down";

std::string RequireCallerIdentifier(std::string_view identifier) {
    return RequireIdentifier(Json(std::string(identifier)),
                             "track_irregularity_identifier",
                             "track irregularity identifier");
}

std::vector<double> RequireFiniteColumn(const Json& root,
                                        std::string_view key) {
    const std::string key_string(key);
    const std::string path = "$." + key_string;
    const Json& array = root.at(key_string);
    RequireArray(array, path);
    std::vector<double> result;
    result.reserve(array.size());
    for (std::size_t index = 0; index < array.size(); ++index) {
        result.push_back(
            RequireFiniteNumber(array[index], ElementPath(path, index)));
    }
    return result;
}

IrregularitySeries DecodeSeries(const std::string& text, const std::string& expected_identifier,
                                std::string_view value_key, SourceText source_text) {
    const std::array<std::string_view, 3> keys{"series_identifier", "track_station_meters",
                                               value_key};
    const Json root = ParseStrictJsonObject(text, keys, keys, source_text);
    const std::string identifier =
        RequireIdentifier(root.at("series_identifier"), "$.series_identifier",
                          "track irregularity series identifier", source_text);
    if (identifier != expected_identifier) {
        if (source_text == SourceText::kOmit)
            throw std::invalid_argument("$.series_identifier differs from the field manifest");
        throw std::invalid_argument("$.series_identifier is '" + identifier +
                                    "', but the field manifest references '" + expected_identifier +
                                    "'");
    }

    IrregularitySeries result{.identifier = identifier};
    result.stations = RequireFiniteColumn(root, "track_station_meters");
    result.values = RequireFiniteColumn(root, value_key);
    if (result.stations.size() != result.values.size()) {
        throw std::invalid_argument("$.track_station_meters and $." + std::string(value_key) +
                                    " must have the same length, but there are " +
                                    std::to_string(result.stations.size()) + " and " +
                                    std::to_string(result.values.size()));
    }
    if (result.stations.size() < 2) {
        throw std::invalid_argument(
            "$.track_station_meters and $." + std::string(value_key) +
            " must each contain at least two values");
    }
    for (std::size_t index = 1; index < result.stations.size(); ++index) {
        if (!(result.stations[index] > result.stations[index - 1])) {
            const auto path = ElementPath("$.track_station_meters", index);
            if (result.stations[index] == result.stations[index - 1])
                throw std::invalid_argument(path + " repeats the station at index " +
                                            std::to_string(index - 1));
            throw std::invalid_argument(path + " must be strictly greater than its predecessor");
        }
    }
    return result;
}

template <typename Base>
struct ChannelError : Base, IrregularityChannelLocation {
    ChannelError(const Base& failure, const IrregularityChannel& channel)
        : Base(std::string(channel.name) + ": " + failure.what()),
          IrregularityChannelLocation{channel.component} {}
};

// Resolve every link before using the file. A missing component can remain in a draft;
// a dangling link cannot establish a location inside the allowed directory.
fs::path ResolveWithin(const fs::path& directory, const fs::path& relative) {
    fs::path resolved = directory;
    const auto follow_link = [&] {
        if (!fs::is_symlink(fs::symlink_status(resolved)))
            return;
        std::error_code error;
        resolved = fs::canonical(resolved, error);
        const auto here = resolved.lexically_relative(directory);
        if (error || here.empty() || here.is_absolute() || *here.begin() == "..")
            throw std::invalid_argument(
                "track irregularity link is unresolved or outside its data directory");
    };
    follow_link();
    for (const auto& component : relative) {
        resolved /= component;
        follow_link();
    }
    return resolved;
}

std::string ReadRegularFile(const fs::path& path, std::string_view description) {
    if (!fs::is_regular_file(path))
        throw std::runtime_error("cannot read " + std::string(description) + " '" + path.string() +
                                 "'");
    return ReadWholeFile(path, description);
}

void WriteBytes(const std::filesystem::path& path, const std::string& bytes) {
    std::ofstream stream;
    stream.exceptions(std::ios::badbit | std::ios::failbit);
    stream.open(path, std::ios::binary);
    stream.write(bytes.data(), static_cast<std::streamsize>(bytes.size()));
    stream.close();
}
void WriteJson(const std::filesystem::path& path, const Json& value) {
    WriteBytes(path, value.dump() + "\n");
}

// Copying a draft omits unavailable input files. Failures writing the destination still propagate.
template <class Read>
auto ReadIfAvailable(Read read) -> std::optional<decltype(read())> {
    try {
        return read();
    } catch (const std::invalid_argument&) {
        return std::nullopt;
    } catch (const std::runtime_error&) {
        return std::nullopt;
    }
}

enum class SeriesRead { kRequireAll, kCopyReadable };

template <class ReadSeries>
TrackIrregularityData DecodeData(const std::string& manifest, ReadSeries read_series,
                                 std::optional<std::string_view> expected,
                                 SeriesRead mode = SeriesRead::kRequireAll) {
    const auto source_text = expected ? SourceText::kInclude : SourceText::kOmit;
    constexpr std::array<std::string_view, 2> header{"track_irregularity_identifier",
                                                     "coordinate_frame"};
    std::vector<std::string_view> keys(header.begin(), header.end());
    for (const auto& channel : kIrregularityChannels)
        keys.push_back(channel.manifest_key);
    const auto root = ParseStrictJsonObject(manifest, keys, header, source_text);
    TrackIrregularityData result;
    result.identifier = RequireIdentifier(root.at("track_irregularity_identifier"),
                                          "$.track_irregularity_identifier",
                                          "track irregularity identifier", source_text);
    if (expected && result.identifier != *expected)
        throw std::invalid_argument("$.track_irregularity_identifier is '" + result.identifier +
                                    "', but the caller requested '" + std::string(*expected) + "'");
    if (RequireString(root.at("coordinate_frame"), "$.coordinate_frame") != kCoordinateFrame)
        ThrowExpected("$.coordinate_frame", "'" + std::string(kCoordinateFrame) +
                                                "', the only convention this loader implements");
    for (std::size_t i = 0; i < result.channels.size(); ++i) {
        const auto& channel = kIrregularityChannels[i];
        try {
            const auto path = "$." + std::string(channel.manifest_key);
            if (!root.contains(channel.manifest_key)) {
                if (channel.required)
                    throw std::invalid_argument("missing required key " + path);
                continue;
            }
            const auto id = RequireIdentifier(root.at(channel.manifest_key), path,
                                              "track irregularity series identifier", source_text);
            const auto decode = [&] {
                return DecodeSeries(read_series(id), id, channel.value_key, source_text);
            };
            result.channels[i] =
                mode == SeriesRead::kCopyReadable
                    ? ReadIfAvailable(decode).value_or(IrregularitySeries{.identifier = id})
                    : decode();
        } catch (const std::invalid_argument& e) {
            throw ChannelError(e, channel);
        } catch (const std::runtime_error& e) {
            throw ChannelError(e, channel);
        }
    }
    return result;
}
}  // namespace

TrackIrregularityData DecodeTrackIrregularityData(
    const std::string& manifest,
    const std::function<std::string(const std::string&)>& read_series) {
    return DecodeData(manifest, read_series, std::nullopt);
}

fs::path internal::ImportedManifestReference(std::string_view reference) {
    const fs::path path(reference);
    if (!path.has_parent_path() || *path.begin() != kProjectImportsDirectory ||
        path.filename().empty() ||
        std::ranges::any_of(path,
                            [](const fs::path& component) {
                                return component == ".." || component.has_root_path();
                            }) ||
        reference.find('\0') != reference.npos || reference.find('\\') != reference.npos ||
        reference != path.lexically_normal().generic_string())
        throw std::invalid_argument(
            "$.track.irregularity.manifest_path must be a normalized relative filename inside "
            "imports/");
    return path;
}

fs::path internal::ProjectImportsDirectory(const fs::path& project_directory) {
    const auto imports =
        fs::weakly_canonical(fs::absolute(project_directory)) / kProjectImportsDirectory;
    return ResolveWithin(imports, {});
}

static TrackIrregularityData ReadImportedPackage(const fs::path& project_directory,
                                                 const fs::path& reference, SeriesRead mode) {
    const auto imports = internal::ProjectImportsDirectory(project_directory);
    const auto path = internal::ImportedManifestReference(reference.generic_string());
    const auto manifest =
        ResolveWithin(imports, path.lexically_relative(internal::kProjectImportsDirectory));
    return DecodeData(
        ReadRegularFile(manifest, "track irregularity field manifest"),
        [&](const std::string& id) {
            const auto file =
                ResolveWithin(manifest.parent_path(), fs::path("series") / (id + ".json"));
            return ReadRegularFile(file, "track irregularity series");
        },
        std::nullopt, mode);
}

TrackIrregularityData internal::ReadImportedIrregularity(const fs::path& project_directory,
                                                         const fs::path& reference) {
    return ReadImportedPackage(project_directory, reference, SeriesRead::kRequireAll);
}

SpatialField TrackIrregularityData::MakeField() const {
    RequireCallerIdentifier(identifier);
    for (const auto& channel : channels)
        if (!channel.identifier.empty())
            RequireCallerIdentifier(channel.identifier);
    const auto& [lateral, vertical, gauge, roll] = channels;
    return {lateral.stations, lateral.values, vertical.stations, vertical.values,
            gauge.stations,   gauge.values,   roll.stations,     roll.values};
}

std::filesystem::path TrackIrregularityLibrary(const std::filesystem::path& root) {
    if (root.empty())
        throw std::invalid_argument("track irregularity data root must be supplied explicitly");
    return root / "track_library" / "irregularities";
}

TrackIrregularityData ReadLibraryIrregularity(const std::filesystem::path& root,
                                              std::string_view identifier) {
    const auto directory = TrackIrregularityLibrary(root);
    const auto manifest = directory / (RequireCallerIdentifier(identifier) + ".json");
    return DecodeData(
        ReadWholeFile(manifest, "track irregularity field manifest"),
        [&](const std::string& id) {
            return ReadWholeFile(directory / "series" / (id + ".json"),
                                 "track irregularity series");
        },
        identifier);
}

SpatialField LoadTrackIrregularityFieldFromDataRoot(const std::filesystem::path& root,
                                                    std::string_view identifier) {
    auto resolved = ResolveTrackIrregularityField(
        root, FrozenTrackIrregularityFieldSource{std::string(identifier)});
    return std::move(*resolved.field);
}

void internal::WriteTrackIrregularityPackage(const TrackIrregularityData& data,
                                             const std::filesystem::path& manifest) {
    Json description{{"track_irregularity_identifier", data.identifier},
                     {"coordinate_frame", kCoordinateFrame}};
    const auto series = manifest.parent_path() / "series";
    std::filesystem::create_directory(series);
    for (std::size_t i = 0; i < data.channels.size(); ++i) {
        const auto& row = data.channels[i];
        if (row.identifier.empty())
            continue;
        const auto& spec = kIrregularityChannels[i];
        description[spec.manifest_key] = row.identifier;
        if (row.stations.empty())
            continue;  // Missing file in a saved draft.
        WriteJson(series / (row.identifier + ".json"), Json{{"series_identifier", row.identifier},
                                                            {"track_station_meters", row.stations},
                                                            {spec.value_key, row.values}});
    }
    WriteJson(manifest, description);
}

void internal::CopyTrackIrregularityPackage(const fs::path& project_directory,
                                            const fs::path& reference, const fs::path& target) {
    const auto data = ReadIfAvailable([&] {
        return ReadImportedPackage(project_directory, reference, SeriesRead::kCopyReadable);
    });
    if (data)
        WriteTrackIrregularityPackage(*data, target);
}
}  // namespace orvd::configuration
