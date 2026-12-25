#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <functional>
#include <stdexcept>
#include <string>
#include <string_view>

#include "orvd/configuration/load_track_irregularity_field.h"

namespace {

using orvd::configuration::LoadTrackIrregularityFieldFromDataRoot;

constexpr std::string_view kManifest = R"json({
  "track_irregularity_identifier": "synthetic_nonuniform",
  "coordinate_frame": "track_lateral_right_vertical_down",
  "lateral_series_identifier": "synthetic_lateral",
  "vertical_series_identifier": "synthetic_vertical"
})json";

constexpr std::string_view kLateralSeries = R"json({
  "series_identifier": "synthetic_lateral",
  "track_station_meters": [0.0, 0.7, 2.0],
  "displacement_meters": [1.0, 2.4, 5.0]
})json";

constexpr std::string_view kVerticalSeries = R"json({
  "series_identifier": "synthetic_vertical",
  "track_station_meters": [-1.0, 0.5, 1.75, 3.0],
  "displacement_meters": [7.0, 2.5, -1.25, -5.0]
})json";

int failures = 0;

void Require(bool condition, std::string_view message) {
    if (!condition) {
        std::fprintf(stderr, "track irregularity loading: %.*s\n",
                     static_cast<int>(message.size()), message.data());
        ++failures;
    }
}

void Write(const std::filesystem::path& path, std::string_view contents) {
    std::filesystem::create_directories(path.parent_path());
    std::ofstream output(path, std::ios::binary);
    if (!output || !(output << contents)) {
        throw std::runtime_error("could not write test track irregularity asset");
    }
}

std::string ReplaceOnce(std::string source, std::string_view needle,
                        std::string_view replacement) {
    const std::size_t position = source.find(needle);
    if (position == std::string::npos ||
        source.find(needle, position + needle.size()) != std::string::npos) {
        throw std::runtime_error("test mutation did not identify one substring");
    }
    source.replace(position, needle.size(), replacement);
    return source;
}

struct AssetPaths {
    std::filesystem::path manifest;
    std::filesystem::path lateral;
    std::filesystem::path vertical;
};

AssetPaths WriteValidAssets(const std::filesystem::path& data_root) {
    const std::filesystem::path directory =
        data_root / "track_library" / "irregularities";
    const std::filesystem::path series = directory / "series";
    AssetPaths paths{directory / "synthetic_nonuniform.json",
                     series / "synthetic_lateral.json",
                     series / "synthetic_vertical.json"};
    Write(paths.manifest, kManifest);
    Write(paths.lateral, kLateralSeries);
    Write(paths.vertical, kVerticalSeries);
    return paths;
}

void ExpectInvalid(const std::filesystem::path& data_root,
                   const std::function<void(const AssetPaths&)>& mutate,
                   std::string_view diagnostic_fragment) {
    std::filesystem::remove_all(data_root);
    const AssetPaths paths = WriteValidAssets(data_root);
    mutate(paths);
    try {
        static_cast<void>(LoadTrackIrregularityFieldFromDataRoot(
            data_root, "synthetic_nonuniform"));
    } catch (const std::invalid_argument& error) {
        if (std::string_view(error.what()).find(diagnostic_fragment) ==
            std::string_view::npos) {
            std::fprintf(stderr,
                         "track irregularity loading: expected diagnostic "
                         "containing '%.*s', got '%s'\n",
                         static_cast<int>(diagnostic_fragment.size()),
                         diagnostic_fragment.data(), error.what());
            ++failures;
        }
        return;
    }
    throw std::runtime_error("invalid track irregularity asset was accepted");
}

void CheckIndependentNonuniformSeriesAndLifetime(
    const std::filesystem::path& data_root) {
    std::filesystem::remove_all(data_root);
    const auto library_root = data_root / "library_root";
    const auto series = WriteValidAssets(library_root).lateral.parent_path();
    const auto shared = data_root / "shared_series";
    std::filesystem::rename(series, shared);
    std::filesystem::create_directory_symlink(std::filesystem::absolute(shared), series);
    auto field = LoadTrackIrregularityFieldFromDataRoot(library_root, "synthetic_nonuniform");
    std::filesystem::remove_all(data_root);

    constexpr double kStation = 1.25;
    Require(field.GaugeNarrowingMeters(kStation) == 0.0 &&
                field.RollRadians(kStation) == 0.0,
            "an omitted physical channel must be zero");
    Require(std::abs(field.LateralDisplacementMeters(kStation) - 3.5) < 1.0e-14,
            "lateral values did not use the lateral series");
    Require(std::abs(field.LateralSlopeMetersPerMeter(kStation) - 2.0) < 1.0e-14,
            "lateral slopes did not use the lateral series");
    Require(std::abs(field.VerticalDisplacementMeters(kStation) - 0.25) < 1.0e-14,
            "vertical values did not use the independent vertical grid");
    Require(std::abs(field.VerticalSlopeMetersPerMeter(kStation) + 3.0) < 1.0e-14,
            "vertical slopes did not use the independent vertical grid");

    Require(field.LateralDisplacementMeters(-4.0) == 0.0 &&
                field.LateralSlopeMetersPerMeter(-4.0) == 0.0 &&
                field.VerticalDisplacementMeters(9.0) == 0.0 &&
                field.VerticalSlopeMetersPerMeter(9.0) == 0.0,
            "an excitation remains active outside its declared station "
            "interval");
}

void CheckAarComponents(const std::filesystem::path& data_root,
                        std::string_view grade, double station,
                        double expected_gauge, double expected_roll) {
    const std::string prefix(grade);
    const auto complete = LoadTrackIrregularityFieldFromDataRoot(
        data_root, prefix + "_irregularity");
    const auto lateral_vertical = LoadTrackIrregularityFieldFromDataRoot(
        data_root, prefix + "_lateral_vertical_irregularity");
    Require(std::abs(complete.GaugeNarrowingMeters(station) - expected_gauge) <
                    1e-14 &&
                std::abs(complete.RollRadians(station) - expected_roll) < 1e-14,
            "AAR gauge and roll do not match the reference channels");
    for (const double s : {0.0, station - 0.037, station, 1200.0}) {
        Require(complete.LateralDisplacementMeters(s) ==
                        lateral_vertical.LateralDisplacementMeters(s) &&
                    complete.VerticalDisplacementMeters(s) ==
                        lateral_vertical.VerticalDisplacementMeters(s) &&
                    complete.LateralSlopeMetersPerMeter(s) ==
                        lateral_vertical.LateralSlopeMetersPerMeter(s) &&
                    complete.VerticalSlopeMetersPerMeter(s) ==
                        lateral_vertical.VerticalSlopeMetersPerMeter(s),
                "AAR component selection changed the shared displacement series");
        Require(lateral_vertical.GaugeNarrowingMeters(s) == 0.0 &&
                    lateral_vertical.GaugeSlopeMetersPerMeter(s) == 0.0 &&
                    lateral_vertical.RollRadians(s) == 0.0 &&
                    lateral_vertical.RollSlopeRadiansPerMeter(s) == 0.0,
                "the lateral/vertical asset acquired gauge or roll excitation");
    }
}

void CheckGaugeAndRoll(const std::filesystem::path& data_root) {
    const auto paths = WriteValidAssets(data_root);
    const std::string manifest = ReplaceOnce(
        std::string(kManifest), "\"synthetic_vertical\"",
        "\"synthetic_vertical\",\n"
        "  \"gauge_series_identifier\": \"synthetic_gauge\",\n"
        "  \"roll_series_identifier\": \"synthetic_roll\"");
    Write(paths.manifest, manifest);
    const auto series = paths.lateral.parent_path();
    Write(series / "synthetic_gauge.json", R"json({
      "series_identifier":"synthetic_gauge",
      "track_station_meters":[0,2],"displacement_meters":[0.002,0.006]
    })json");
    Write(series / "synthetic_roll.json", R"json({
      "series_identifier":"synthetic_roll",
      "track_station_meters":[-1,3],"angle_radians":[-0.001,0.003]
    })json");
    const auto field = LoadTrackIrregularityFieldFromDataRoot(
        data_root, "synthetic_nonuniform");
    Require(std::abs(field.GaugeNarrowingMeters(1.0) - 0.004) < 1e-16 &&
                std::abs(field.RollRadians(1.0) - 0.001) < 1e-16 &&
                std::abs(field.GaugeSlopeMetersPerMeter(1.0) - 0.002) < 1e-16 &&
                std::abs(field.RollSlopeRadiansPerMeter(1.0) - 0.001) < 1e-16,
            "gauge and roll bindings, units or independent grids were lost");
    Write(series / "synthetic_roll.json", R"json({
      "series_identifier":"synthetic_roll",
      "track_station_meters":[-1,3],"displacement_meters":[-0.001,0.003]
    })json");
    bool rejected = false;
    try {
        static_cast<void>(LoadTrackIrregularityFieldFromDataRoot(
            data_root, "synthetic_nonuniform"));
    } catch (const std::invalid_argument&) {
        rejected = true;
    }
    Require(rejected, "a roll series using length units was accepted");
}

void CheckStrictRejections(const std::filesystem::path& data_root) {
    ExpectInvalid(
        data_root,
        [](const AssetPaths& paths) {
            Write(paths.manifest,
                  ReplaceOnce(std::string(kManifest),
                              "\"track_irregularity_identifier\": "
                              "\"synthetic_nonuniform\",",
                              "\"track_irregularity_identifier\": "
                              "\"synthetic_nonuniform\", "
                              "\"track_irregularity_identifier\": "
                              "\"synthetic_nonuniform\","));
        },
        "duplicate JSON object key at $.track_irregularity_identifier");
    ExpectInvalid(
        data_root,
        [](const AssetPaths& paths) {
            Write(paths.manifest,
                  ReplaceOnce(std::string(kManifest),
                              "\"coordinate_frame\":",
                              "\"unclaimed_key\": 4,\n  \"coordinate_frame\":"));
        },
        "$.unclaimed_key");
    ExpectInvalid(
        data_root,
        [](const AssetPaths& paths) {
            Write(paths.manifest,
                  ReplaceOnce(std::string(kManifest),
                              ",\n  \"vertical_series_identifier\": "
                              "\"synthetic_vertical\"\n",
                              ""));
        },
        "$.vertical_series_identifier");
    ExpectInvalid(
        data_root,
        [](const AssetPaths& paths) {
            Write(paths.manifest,
                  ReplaceOnce(std::string(kManifest),
                              "\"track_lateral_right_vertical_down\"",
                              "8"));
        },
        "$.coordinate_frame");
    ExpectInvalid(
        data_root,
        [](const AssetPaths& paths) {
            Write(paths.manifest,
                  ReplaceOnce(std::string(kManifest),
                              "\"synthetic_lateral\"",
                              "\"synthetic lateral\""));
        },
        "outside [A-Za-z0-9._-]");
    ExpectInvalid(
        data_root,
        [](const AssetPaths& paths) {
            Write(paths.manifest,
                  ReplaceOnce(std::string(kManifest),
                              "\"synthetic_nonuniform\"",
                              "\"different_field\""));
        },
        "but the caller requested");
    ExpectInvalid(
        data_root,
        [](const AssetPaths& paths) {
            Write(paths.lateral,
                  ReplaceOnce(std::string(kLateralSeries),
                              "\"synthetic_lateral\"",
                              "\"different_series\""));
        },
        "but the field manifest references");
    ExpectInvalid(
        data_root,
        [](const AssetPaths& paths) {
            Write(paths.lateral,
                  ReplaceOnce(std::string(kLateralSeries),
                              "[1.0, 2.4, 5.0]", "[1.0, 2.4]"));
        },
        "must have the same length");
    ExpectInvalid(
        data_root,
        [](const AssetPaths& paths) {
            Write(paths.lateral,
                  ReplaceOnce(
                      ReplaceOnce(std::string(kLateralSeries),
                                  "[0.0, 0.7, 2.0]", "[0.0]"),
                      "[1.0, 2.4, 5.0]", "[1.0]"));
        },
        "at least two values");
    ExpectInvalid(
        data_root,
        [](const AssetPaths& paths) {
            Write(paths.lateral,
                  ReplaceOnce(std::string(kLateralSeries), "0.7", "1e400"));
        },
        "not representable");
    ExpectInvalid(
        data_root,
        [](const AssetPaths& paths) {
            Write(paths.lateral,
                  ReplaceOnce(std::string(kLateralSeries),
                              "[0.0, 0.7, 2.0]", "[0.0, 2.0, 0.7]"));
        },
        "must be strictly greater than its predecessor");
}

void CheckMissingSeriesFailsLoudly(const std::filesystem::path& data_root) {
    std::filesystem::remove_all(data_root);
    const AssetPaths paths = WriteValidAssets(data_root);
    std::filesystem::remove(paths.vertical);
    try {
        static_cast<void>(LoadTrackIrregularityFieldFromDataRoot(
            data_root, "synthetic_nonuniform"));
    } catch (const std::runtime_error& error) {
        Require(std::string_view(error.what()).find("synthetic_vertical.json") !=
                    std::string_view::npos,
                "missing series diagnostic does not identify its path");
        return;
    }
    throw std::runtime_error("a missing referenced series was accepted");
}

void CheckPublicIrregularityAsset(
    const std::filesystem::path& source_data_root,
    std::string_view identifier, double gate_start_meters,
    double gate_end_meters, std::size_t sample_count, double sample_station_meters,
    double expected_lateral_meters, double expected_vertical_meters,
    double lateral_slope, double vertical_slope) {
    const auto field = LoadTrackIrregularityFieldFromDataRoot(
        source_data_root, identifier);
    const auto channels = field.splines();
    for (const auto* channel : {channels.lateral, channels.vertical,
                                channels.gauge, channels.roll}) {
        if (!channel) continue;
        Require(channel->is_uniform() && channel->size() == sample_count &&
                    channel->knot(0) == gate_start_meters &&
                    channel->knot(sample_count - 1) == gate_end_meters &&
                    std::abs(channel->EvaluateFirstDerivative(gate_start_meters)) <= 1e-10 &&
                    std::abs(channel->EvaluateFirstDerivative(gate_end_meters)) <= 1e-10,
                "unexpected public series grid or endpoint slope");
    }
    Require(field.LateralDisplacementMeters(-0.1) == 0.0 &&
                field.VerticalDisplacementMeters(-0.1) == 0.0 &&
                field.LateralSlopeMetersPerMeter(-0.1) == 0.0 &&
                field.VerticalSlopeMetersPerMeter(-0.1) == 0.0 &&
                field.LateralDisplacementMeters(gate_end_meters + 0.1) == 0.0 &&
                field.VerticalDisplacementMeters(gate_end_meters + 0.1) == 0.0 &&
                field.LateralSlopeMetersPerMeter(gate_end_meters + 0.1) == 0.0 &&
                field.VerticalSlopeMetersPerMeter(gate_end_meters + 0.1) == 0.0,
            "a public irregularity asset remains active outside its domain");
    Require(field.LateralDisplacementMeters(0.0) == 0.0 &&
                field.VerticalDisplacementMeters(0.0) == 0.0 &&
                field.LateralDisplacementMeters(gate_start_meters - 0.1) == 0.0 &&
                field.VerticalDisplacementMeters(gate_start_meters - 0.1) == 0.0 &&
                field.LateralDisplacementMeters(gate_start_meters) == 0.0 &&
                field.VerticalDisplacementMeters(gate_start_meters) == 0.0 &&
                field.LateralDisplacementMeters(gate_end_meters) == 0.0 &&
                field.VerticalDisplacementMeters(gate_end_meters) == 0.0,
            "a public irregularity asset does not close at its gate");
    Require(field.LateralDisplacementMeters(gate_start_meters + 0.1) != 0.0 &&
                field.VerticalDisplacementMeters(gate_start_meters + 0.1) != 0.0 &&
                field.LateralDisplacementMeters(gate_end_meters - 0.1) != 0.0 &&
                field.VerticalDisplacementMeters(gate_end_meters - 0.1) != 0.0,
            "a public irregularity asset lost a fade window");
    Require(std::abs(field.LateralDisplacementMeters(sample_station_meters) -
                     expected_lateral_meters) <= 1.0e-14 &&
                std::abs(field.VerticalDisplacementMeters(sample_station_meters) -
                     expected_vertical_meters) <= 1.0e-14,
            "a public irregularity asset's frozen point values drifted");
    Require(std::abs(field.LateralSlopeMetersPerMeter(sample_station_meters) -
                     lateral_slope) < 1e-12 &&
                std::abs(field.VerticalSlopeMetersPerMeter(sample_station_meters) -
                         vertical_slope) < 1e-12,
            "interpolated slopes between presampling stations drifted");
}

}  // namespace

int main(int argc, char* argv[]) {
    try {
        if (argc != 3) {
            throw std::invalid_argument(
                "expected the source and scratch data-root paths");
        }
        const std::filesystem::path source_data_root = argv[1];
        const std::filesystem::path data_root = argv[2];
        CheckAarComponents(source_data_root, "aar5", 450.0,
                           -0.006383305877040142, -1.3860746908867493e-05);
        CheckAarComponents(source_data_root, "aar6", 150.0,
                           -0.001312125294545198, 0.0018388711147908703);
        CheckPublicIrregularityAsset(
            source_data_root, "aar5_irregularity", 160.0, 1100.0, 15652, 450.0,
            -0.00613251085353736, -0.003995648995186186,
            -0.0013369202794396885, -0.0007885062519200211);
        CheckPublicIrregularityAsset(
            source_data_root, "aar6_irregularity", 50.0, 300.0, 3331, 150.0,
            0.0008939309135162585, 0.004274690934273617,
            0.0003893028753889656, -0.0003838627521602677);
        CheckPublicIrregularityAsset(
            source_data_root, "erri_low_irregularity", 50.0, 500.0, 7498, 250.0,
            -0.0009858713876846066, -0.0006458249345042143,
            0.000263343034467083, 0.00011119594799573551);
        const auto aar5 = LoadTrackIrregularityFieldFromDataRoot(
            source_data_root, "aar5_irregularity");
        Require(std::abs(aar5.VerticalDisplacementMeters(920.0) +
                         0.002809889398337549) < 1e-14,
                "AAR5 lost the part beyond the original run");
        CheckIndependentNonuniformSeriesAndLifetime(data_root);
        CheckGaugeAndRoll(data_root);
        CheckStrictRejections(data_root);
        CheckMissingSeriesFailsLoudly(data_root);
        std::filesystem::remove_all(data_root);
    } catch (const std::exception& error) {
        std::fprintf(stderr, "track irregularity field loading failed: %s\n",
                     error.what());
        return 1;
    }
    return failures == 0 ? 0 : 1;
}
