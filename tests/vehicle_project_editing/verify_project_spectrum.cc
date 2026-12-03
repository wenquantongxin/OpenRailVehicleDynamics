#include <algorithm>
#include <bit>
#include <cstdio>
#include <fstream>
#include <limits>
#include <nlohmann/json.hpp>
#include <numeric>
#include <stdexcept>

#include "orvd/configuration/load_track_geometry.h"
#include "orvd/track_irregularity/composite_track_irregularity_generator.h"
#include "orvd/vehicle_project/project_irregularity.h"
#include "orvd/vehicle_project/vehicle_project_file_reading_and_writing.h"
#include "orvd/vehicle_project_editing/vehicle_project_editing_session.h"

namespace {
using namespace orvd;
using namespace vehicle_project_editing;
namespace ti = track_irregularity;
constexpr std::uint64_t seed = 9007199254740993ULL;
constexpr ti::TrackStationGridSpec grid{0, 100, 0.25};
constexpr ti::TrackIrregularityPlacementSpec placement{10, 90, 10, 10};
constexpr ti::SpatialFrequencyGridSpec band{0.05, 0.25, 41};
const SequenceSubject component{"spectrum", "components"}, transition{"spectrum", "transitions"};

void Require(bool ok, const char* message) {
    if (!ok)
        throw std::runtime_error(message);
}
void Set(VehicleProjectEditingSession& session, const PropertySubject& subject,
         std::string_view name, const PropertyValue& value) {
    const auto edit = session.SetSubjectProperty(subject, name, value);
    if (!edit)
        throw std::runtime_error(edit.error().reason);
}
bool Same(double a, double b) {
    return std::bit_cast<std::uint64_t>(a) == std::bit_cast<std::uint64_t>(b);
}

// Build the reference field directly from the generator's knots inside its excitation interval.
void Compare(VehicleProjectEditingSession& session, const auto& generated) {
    const auto& knots = generated.track_station_meters;
    const auto& window = generated.metadata.specification.placement;
    const auto first = std::ranges::lower_bound(knots, window.start_meters);
    const auto last = std::ranges::upper_bound(knots, window.end_meters);
    const std::span<const double> stations(first, last);
    const auto active = [&](const auto& data) {
        return std::span<const double>(data).subspan(first - knots.begin(), stations.size());
    };
    const configuration::SpatialField expected(
        stations, active(generated.lateral_displacement_meters), stations,
        active(generated.vertical_displacement_meters));
    const auto result =
        vehicle_project::ResolveProjectIrregularity(session.project().track->irregularity, {}, {});
    const auto& field = *result;
    using Field = configuration::SpatialField;
    for (auto eval : {&Field::LateralDisplacementMeters, &Field::VerticalDisplacementMeters,
                      &Field::LateralSlopeMetersPerMeter, &Field::VerticalSlopeMetersPerMeter}) {
        const auto compare_at = [&](double s) {
            Require(Same((field.*eval)(s), (expected.*eval)(s)),
                    "generated value or slope differs at a knot, midpoint or boundary");
        };
        for (std::size_t i = 0; i < knots.size(); ++i) {
            compare_at(knots[i]);
            if (i > 0)
                compare_at(std::midpoint(knots[i - 1], knots[i]));
        }
    }
    Require(!field.splines().gauge && !field.splines().roll,
            "the generator supplied gauge or roll");
    for (auto [page, eval] :
         {std::pair{ProjectSettings::kAlignment, &Field::LateralDisplacementMeters},
          std::pair{ProjectSettings::kLevel, &Field::VerticalDisplacementMeters}}) {
        const auto plot =
            session.ReadPlot(page, std::array{window.start_meters - 1, window.end_meters + 1}, 657)
                .value();
        for (const auto& [s, value] : plot.curves.front().points)
            Require(Same(value, (expected.*eval)(s)), "drawn spectrum differs from the generator");
    }
}
void RequireLocation(VehicleProjectEditingSession& session, const PropertySubject& subject,
                     std::optional<std::string> field) {
    const auto& problems = session.CheckMechanics().refusals;
    if (problems.size() != 1 || problems.front().subject != subject ||
        problems.front().property_name != field)
        throw std::runtime_error(
            "expected spectrum refusal at " + field.value_or("table") + ", got " +
            (problems.empty() ? "no refusal"
                              : problems.front().property_name.value_or("table") + ": " +
                                    problems.front().reason));
}

void VerifySpectrumWarnings(const vehicle_project::VehicleProject& project,
                            const std::filesystem::path& root, const std::filesystem::path& work) {
    for (const double length : {80., 199.75, 200., 200.25}) {
        const auto warning = ti::HarmonicPhaseRecurrenceWarning(band, 10., 10. + length);
        Require(warning.has_value() == (length == 200.25), "wrong recurrence boundary");
    }
    const auto rounded = ti::HarmonicPhaseRecurrenceWarning(
        {1.0 / 70.0, 1.0 / 2.0, 101}, 50'000, 52'123.4);
    Require(rounded && rounded->reason.contains("2123.4 m") &&
                rounded->reason.contains("205.882 m"),
            "expected compact lengths in the recurrence warning");
    // Here the lowest frequency is 1.5 frequency steps. A shift of 16 m
    // advances every harmonic by a half-turn, preserving their relative phases.
    const auto shifted = ti::HarmonicPhaseRecurrenceWarning({.09375, .21875, 3}, 0, 32);
    Require(
        shifted && shifted->reason.contains("relative phases") && shifted->reason.contains("16 m"),
        "expected a relative-phase recurrence");

    // Only the middle component spans more than 200 m, including both blends
    // and clipped at both ends by the excitation [60, 261].
    const auto blends = ti::CollectSpectrumWarnings({{{ti::AarTrackClass::kAar5, band},
                                                      {ti::ErriB176IrregularityLevel::kLow, band},
                                                      {ti::AarTrackClass::kAar6, band}},
                                                     {{10, 70}, {210, 270}},
                                                     {0, 400, .25},
                                                     {60, 261, 10, 10},
                                                     seed});
    Require(
        blends.size() == 1 && blends.front().index == 1 && blends.front().reason.contains("201 m"),
        "wrong active interval for a component");

    VehicleProjectEditingSession session(project, root);
    session.SelectIrregularitySpectrum(ti::AarTrackClass::kAar5);
    const auto check = [](VehicleProjectEditingSession& opened) {
        const auto report = opened.CheckMechanics();
        Require(report.refusals.empty() && report.warnings.size() == 1 && opened.preview() &&
                    opened.preview()->project_revision == opened.revision(),
                "the default spectrum must pass with one warning and a current preview");
        const auto& warning = report.warnings.front();
        Require(warning.subject == PropertySubject{SequenceSubject{"spectrum", "components", 0}} &&
                    warning.property_name == "frequency_count" &&
                    warning.reason.contains("2000 m") && warning.reason.contains("200 m"),
                "expected the 200 m recurrence at the component's frequency count");
    };
    check(session);
    const vehicle_project::VehicleProjectFileLocation file{work, "spectrum_warning"};
    session.SaveVehicleProjectAs(file);
    auto reopened = VehicleProjectEditingSession::OpenTemplate(file, root);
    check(reopened);
    const auto& spec =
        std::get<vehicle_project::ProjectSpectrum>(reopened.project().track->irregularity);
    Compare(reopened,
            ti::GenerateAarTrackIrregularity({ti::AarTrackClass::kAar5, band, spec.station_grid,
                                              spec.placement, spec.realization_seed}));
}

void Exercise(const std::filesystem::path& root, const std::filesystem::path& work) {
    const auto dir = root / "tools/vehicle_modeling_service/project_templates";
    auto project = vehicle_project::ReadVehicleProjectFile({dir, "single_body"});
    project.track.emplace(configuration::LoadTrackGeometryRecordFromJsonFile(
                              root / "track_library/geometries/straight_level_2000m.json"),
                          configuration::LoadTrackCrossSectionFromJsonFile(
                              root / "track_library/cross_sections/standard_gauge.json"));
    std::filesystem::create_directories(work);
    VerifySpectrumWarnings(project, root, work);
    auto& geometry = project.track->geometry;
    geometry.start_track_station_meters = 50000.;
    for (auto* profile : {&geometry.curvature_profile, &geometry.superelevation_profile})
        std::get<configuration::ConstantScalarSegment>(profile->segments.front()).length_meters =
            123.4;
    std::get<track_geometry::ConstantGradeSegment>(geometry.vertical_profile.segments.front())
        .length_meters = 123.4;
    auto invalid_line = project;
    invalid_line.track->geometry.station_node_spacing_meters = 0;
    VehicleProjectEditingSession draft_line(std::move(invalid_line), root);
    draft_line.SelectIrregularitySpectrum(ti::AarTrackClass::kAar5);
    RequireLocation(draft_line, ProjectSettings::kTrackGeometry, "station_node_spacing_meters");
    const vehicle_project::ElementReference body{
        vehicle_project::ElementKind::kRigidBody,
        project.vehicle_definition.rigid_bodies.front().name};
    VehicleProjectEditingSession session(std::move(project), root);
    const auto settings = ProjectSettings::kSpectrumParameters;
    const SequenceSubject first{component.group, component.table, 0};
    session.SelectIrregularitySpectrum(ti::AarTrackClass::kAar5);
    const auto& initial =
        std::get<vehicle_project::ProjectSpectrum>(session.project().track->irregularity);
    Require(initial.station_grid.start_meters == 50000. &&
                initial.station_grid.end_meters == 50000. + 123.4 &&
                initial.placement.start_meters == initial.station_grid.start_meters &&
                initial.placement.end_meters == initial.station_grid.end_meters,
            "initial sampling and excitation must cover the project's line");
    Require(session.CheckMechanics().refusals.empty(), "default spectrum at 50000 m was refused");
    const auto& initial_band = initial.components.front();
    Compare(session,
            ti::GenerateAarTrackIrregularity(
                {ti::AarTrackClass::kAar5,
                 {1.0 / initial_band.maximum_wavelength_meters,
                  1.0 / initial_band.minimum_wavelength_meters, initial_band.frequency_count},
                 initial.station_grid,
                 initial.placement,
                 initial.realization_seed}));
    Set(session, settings, "placement.fade_in_length_meters",
        initial.placement.fade_in_length_meters + initial.station_grid.spacing_meters / 4);
    RequireLocation(session, settings, "placement.fade_in_length_meters");
    session.Undo();
    Require(!vehicle_project::SpectrumPropertyForParameter("unmapped_parameter"),
            "an unknown kernel parameter must have no property");

    Set(session, settings, "station_grid.start_meters", grid.start_meters);
    Set(session, settings, "station_grid.end_meters", grid.end_meters);
    Set(session, settings, "station_grid.spacing_meters", grid.spacing_meters);
    Set(session, settings, "placement.start_meters", placement.start_meters);
    Set(session, settings, "placement.end_meters", placement.end_meters);
    Set(session, settings, "placement.fade_in_length_meters", placement.fade_in_length_meters);
    Set(session, settings, "placement.fade_out_length_meters", placement.fade_out_length_meters);
    Set(session, settings, "realization_seed", PropertyText{std::to_string(seed)});
    Set(session, first, "minimum_wavelength_meters", 4.);
    Set(session, first, "maximum_wavelength_meters", 20.);
    Set(session, first, "frequency_count", static_cast<double>(band.frequency_count));

    const vehicle_project::VehicleProjectFileLocation file{work, "spectrum_probe"};
    for (const auto& choice : vehicle_project::kSpectrumChoices) {
        Set(session, first, "spectrum", PropertyToken{std::string(choice.word)});
        if (const auto* aar = std::get_if<ti::AarTrackClass>(&choice.spectrum)) {
            const auto reference =
                ti::GenerateAarTrackIrregularity({*aar, band, grid, placement, seed});
            Compare(session, reference);
            if (*aar == ti::AarTrackClass::kAar5) {
                session.SaveVehicleProjectAs(file);
                auto single = VehicleProjectEditingSession::OpenTemplate(file, root);
                Compare(single, reference);
                const auto path = vehicle_project::VehicleProjectFilePath(file);
                const auto saved = nlohmann::json::parse(std::ifstream(path));
                for (bool unknown_grade : {true, false}) {
                    auto malformed = saved;
                    auto& record = malformed.at("track").at("irregularity").at("spectrum");
                    if (unknown_grade)
                        record.at("components")[0].at("spectrum") = "aar4";
                    else
                        record.at("realization_seed") = "-1";
                    std::ofstream(path) << malformed.dump();
                    try {
                        (void)vehicle_project::ReadVehicleProjectFile(file);
                        throw std::runtime_error("malformed spectrum file was accepted");
                    } catch (const std::invalid_argument& error) {
                        const std::string key =
                            unknown_grade ? "components[0].spectrum" : "realization_seed";
                        Require(std::string(error.what())
                                    .contains("$.track.irregularity.spectrum." + key),
                                "spectrum decoding missed the field path");
                    }
                }
            }
        } else
            Compare(session, ti::GenerateErriB176TrackIrregularity(
                                 {std::get<ti::ErriB176IrregularityLevel>(choice.spectrum), band,
                                  grid, placement, seed}));
    }

    const auto cached = session.ResolveIrregularityField();
    const auto revision = session.revision();
    session.SelectIrregularitySpectrum(ti::ErriB176IrregularityLevel::kHigh);
    Require(session.revision() == revision && session.ResolveIrregularityField() == cached,
            "selecting spectrum again changed the parameter record");
    Set(session, body, "mass_kilograms", 7.0);
    for (int step = 0; step < 3; ++step) {
        if (step == 1)
            session.Undo();
        if (step == 2)
            session.Redo();
        Require(session.CheckMechanics().refusals.empty() &&
                    session.ResolveIrregularityField() == cached,
                "editing body mass or navigating its history regenerated the same spectrum");
    }
    Set(session, settings, "station_grid.end_meters", -1.0);
    RequireLocation(session, settings, "station_grid.end_meters");
    session.Undo();

    const auto second = session.EditSequence(component, 1, InsertSequenceRow{"aar5"}).value();
    RequireLocation(session, transition, std::nullopt);
    const auto blend = session.EditSequence(transition, 0, InsertSequenceRow{"transition"}).value();
    Set(session, blend, "start_meters", 33.125);
    Set(session, blend, "end_meters", 67.375);
    Set(session, second, "minimum_wavelength_meters", 8.0);
    Set(session, second, "maximum_wavelength_meters", 20.);
    Set(session, second, "frequency_count", 19.0);
    const auto composite =
        ti::GenerateCompositeTrackIrregularity({{{ti::ErriB176IrregularityLevel::kHigh, band},
                                                 {ti::AarTrackClass::kAar5, {0.05, 0.125, 19}}},
                                                {{33.125, 67.375}},
                                                grid,
                                                placement,
                                                seed});
    Require(session.CheckMechanics().refusals.empty(), "composite spectrum was refused");
    Compare(session, composite);
    session.SaveVehicleProjectAs(file);
    auto reopened = VehicleProjectEditingSession::OpenTemplate(file, root);
    Compare(reopened, composite);
    const auto before =
        std::get<vehicle_project::ProjectSpectrum>(reopened.project().track->irregularity);
    auto selected = before;
    selected.components.front().spectrum = ti::AarTrackClass::kAar6;
    reopened.SelectIrregularitySpectrum(ti::AarTrackClass::kAar6);
    Require(std::get<vehicle_project::ProjectSpectrum>(reopened.project().track->irregularity) ==
                selected,
            "choosing another grade must only change the starting spectrum");
    reopened.Undo();
    Require(std::get<vehicle_project::ProjectSpectrum>(reopened.project().track->irregularity) ==
                before,
            "one undo must restore the former spectrum");

    Set(reopened, second, "minimum_wavelength_meters", 0.0);
    RequireLocation(reopened, second, "minimum_wavelength_meters");
    reopened.SaveVehicleProjectAs(file);
    auto draft = VehicleProjectEditingSession::OpenTemplate(file, root);
    RequireLocation(draft, second, "minimum_wavelength_meters");
    reopened.Undo();
    Compare(reopened, composite);
    reopened.Redo();
    RequireLocation(reopened, second, "minimum_wavelength_meters");
    reopened.Undo();
    struct InvalidParameter {
        PropertySubject subject;
        std::string key;
        double value;
    };
    for (const auto& bad :
         std::initializer_list<InvalidParameter>{{settings, "station_grid.spacing_meters", 0},
                                                 {settings, "placement.start_meters", -1},
                                                 {settings, "placement.end_meters", 101},
                                                 {settings, "placement.fade_in_length_meters", -1},
                                                 {settings, "placement.fade_out_length_meters", 0},
                                                 {second, "maximum_wavelength_meters", -1},
                                                 {second, "frequency_count", 1},
                                                 {blend, "start_meters", -1},
                                                 {blend, "end_meters", 30},
                                                 {second, "minimum_wavelength_meters", 0.4}}) {
        Set(reopened, bad.subject, bad.key, bad.value);
        RequireLocation(reopened, bad.subject, bad.key);
        reopened.Undo();
    }
    auto invalid = reopened.project();
    std::get<vehicle_project::ProjectSpectrum>(invalid.track->irregularity)
        .station_grid.start_meters = std::numeric_limits<double>::quiet_NaN();
    VehicleProjectEditingSession nonfinite(std::move(invalid), root);
    RequireLocation(nonfinite, settings, "station_grid.start_meters");

    // This valid count cannot be allocated. A failure from the second component proves that
    // validation finishes before generation even tries to allocate the first component.
    const ti::CompositeTrackIrregularityGenerationSpec invalid_last{
        {{ti::AarTrackClass::kAar5, {0.05, 0.25, std::numeric_limits<std::size_t>::max()}},
         {ti::ErriB176IrregularityLevel::kLow, {0.05, 2.5, 41}}},
        {{30, 50}},
        grid,
        placement,
        seed};
    try {
        (void)ti::GenerateCompositeTrackIrregularity(invalid_last);
        throw std::runtime_error("the invalid last component was accepted");
    } catch (const ti::GenerationParameterError& e) {
        Require(e.index == 1 && e.field == "maximum_cycles_per_meter" &&
                    std::string_view(e.what()).contains("Nyquist"),
                "expected the Nyquist refusal on the last component before generation");
    }
}
}  // namespace
int main(int argc, char** argv) {
    if (argc != 3)
        return 2;
    try {
        Exercise(argv[1], argv[2]);
    } catch (const std::exception& e) {
        std::fprintf(stderr, "%s\n", e.what());
        return 1;
    }
}
