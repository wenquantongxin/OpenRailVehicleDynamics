#include <algorithm>
#include <cmath>
#include <system_error>

#include "configuration_identifier_validation.h"
#include "orvd/configuration/resolve_track_irregularity_field.h"
#include "orvd/vehicle_project/vehicle_project_file_reading_and_writing.h"
#include "orvd/vehicle_project_editing/vehicle_project_editing_session.h"
#include "track_irregularity_package.h"
#include "vehicle_project_spectrum_editing.h"
#include "vehicle_project_track_profile_stations.h"

namespace orvd::vehicle_project_editing {
namespace fs = std::filesystem;
using vehicle_project::ImportedIrregularity;
using vehicle_project::LibraryIrregularity;

namespace {
constexpr std::string_view kImportsDirectory = "imports";

vehicle_project::ProjectSpectrum DefaultSpectrumFor(
    const configuration::TrackGeometryRecord& line) {
    const double start = line.start_track_station_meters;
    double end = start;
    for (const auto& segment : line.curvature_profile.segments)
        end += internal::TrackSegmentLength(segment);
    // Ten equal groups place both 10% fade windows on sampling knots.
    const double groups = std::max(1.0, std::ceil((end - start) / (10 * 0.1)));
    const double spacing = (end - start) / (10 * groups);
    const double fade = groups * spacing;
    return {{start, end, spacing}, {start, end, fade, fade}, 0, {}, {}};
}

auto& IrregularityOf(auto& project) {
    if (!project.track)
        throw std::invalid_argument("track irregularity requires a project with a line");
    return project.track->irregularity;
}
auto* ImportOf(auto& project) {
    return project.track ? std::get_if<ImportedIrregularity>(&project.track->irregularity)
                         : nullptr;
}
fs::path PackagePath(const fs::path& filename, unsigned ordinal) {
    auto folder = filename.stem().string() + "_data";
    if (ordinal > 1)
        folder += "_" + std::to_string(ordinal);
    return fs::path(kImportsDirectory) / folder / filename;
}
}  // namespace

VehicleProjectEditingSession VehicleProjectEditingSession::OpenTemplate(
    const vehicle_project::VehicleProjectFileLocation& file, const fs::path& data_root) {
    VehicleProjectEditingSession session(vehicle_project::ReadVehicleProjectFile(file), data_root);
    session.LocateImportedManifest(file.directory);
    return session;
}

void VehicleProjectEditingSession::LocateImportedManifest(const fs::path& directory) {
    if (const auto* ref = ImportOf(project_))
        import_origins_.emplace(ref->manifest_path, fs::canonical(directory));
}

void VehicleProjectEditingSession::SetIrregularity(vehicle_project::ProjectIrregularity source) {
    auto edited = project_;
    IrregularityOf(edited) = std::move(source);
    AdoptEdit(std::move(edited));
}

void VehicleProjectEditingSession::SelectLibraryIrregularity(std::optional<std::string> id) {
    if (id) {
        configuration::internal::RequireConfigurationIdentifier(
            *id, "track.irregularity.library_identifier", "track irregularity identifier");
        SetIrregularity(LibraryIrregularity{std::move(*id)});
    } else
        SetIrregularity(std::monostate{});
}

VehicleProjectEditingSession::ResolvedSamples::ResolvedSamples(
    configuration::TrackIrregularityData samples)
    : data(std::move(samples)), field(configuration::ResolveTrackIrregularityField(data).field) {}

void VehicleProjectEditingSession::ImportIrregularity(configuration::TrackIrregularityData data) {
    auto imported = std::make_shared<const ResolvedSamples>(std::move(data));
    const fs::path filename = imported->data.identifier + ".json";
    unsigned ordinal = 1;
    auto ref = PackagePath(filename, ordinal);
    while (import_origins_.contains(ref))
        ref = PackagePath(filename, ++ordinal);
    SetIrregularity(ImportedIrregularity{ref});
    import_origins_.emplace(ref, std::move(imported));
}

void VehicleProjectEditingSession::SelectIrregularitySpectrum(
    vehicle_project::TrackIrregularitySpectrum spectrum) {
    const auto* current = std::get_if<vehicle_project::ProjectSpectrum>(&IrregularityOf(project_));
    if (current && !current->components.empty() && current->components.front().spectrum == spectrum)
        return;
    auto selected = current ? *current : DefaultSpectrumFor(project_.track->geometry);
    if (selected.components.empty())
        selected.components.push_back(internal::NewSpectrumComponent(spectrum));
    else
        selected.components.front().spectrum = spectrum;
    SetIrregularity(std::move(selected));
}

std::shared_ptr<const configuration::SpatialField>
VehicleProjectEditingSession::ResolveIrregularityField() {
    if (!project_.track)
        return {};
    const auto& source = project_.track->irregularity;
    if (const auto* spectrum = std::get_if<vehicle_project::ProjectSpectrum>(&source)) {
        if (!generated_field_ || generated_field_->parameters != *spectrum)
            generated_field_ = GeneratedField{
                *spectrum, vehicle_project::ResolveProjectIrregularity(source, data_root_, {})};
        return generated_field_->field;
    }
    if (file_field_)
        return file_field_;
    fs::path directory;
    if (const auto* imported = std::get_if<ImportedIrregularity>(&source)) {
        const auto& origin = import_origins_.at(imported->manifest_path);
        if (const auto* pending = std::get_if<std::shared_ptr<const ResolvedSamples>>(&origin)) {
            file_field_ = (*pending)->field;
            return file_field_;
        }
        directory = std::get<fs::path>(origin);
    }
    file_field_ = vehicle_project::ResolveProjectIrregularity(source, data_root_, directory);
    return file_field_;
}

void VehicleProjectEditingSession::WriteImportedPackage(const fs::path& reference,
                                                        const fs::path& manifest) const {
    const auto& origin = import_origins_.at(reference);
    if (const auto* directory = std::get_if<fs::path>(&origin))
        configuration::internal::WriteTrackIrregularityPackage(
            configuration::internal::ReadTrackIrregularityPackage(*directory / reference), manifest);
    else
        configuration::internal::WriteTrackIrregularityPackage(
            std::get<std::shared_ptr<const ResolvedSamples>>(origin)->data, manifest);
}

std::expected<vehicle_project::VehicleProjectFileLocation, MechanicalCheckMessage>
VehicleProjectEditingSession::FreezeProject(const fs::path& directory) {
    auto report = CheckMechanics();
    if (!report.refusals.empty())
        return std::unexpected(std::move(report.refusals.front()));

    vehicle_project::VehicleProjectFileLocation file{
        fs::absolute(directory),
        associated_file_ ? associated_file_->name : project_.vehicle_definition.vehicle_name};
    if (!fs::create_directory(file.directory))
        throw std::invalid_argument("snapshot directory already exists: " + file.directory.string());
    try {
        auto frozen = project_;
        if (auto* imported = ImportOf(frozen)) {
            const auto source = imported->manifest_path;
            auto local = source.lexically_normal();
            // Keep a project-local package name. External sources get a name in the snapshot.
            if (local.parent_path().parent_path() != kImportsDirectory)
                local = PackagePath(source.filename(), 1);
            WriteImportedPackage(source, file.directory / local);
            imported->manifest_path = std::move(local);
        }
        vehicle_project::WriteVehicleProjectFile(frozen, file);
    } catch (...) {
        std::error_code ignored;
        fs::remove_all(file.directory, ignored);
        throw;
    }
    return file;
}

bool VehicleProjectEditingSession::WriteProjectWithImports(
    vehicle_project::VehicleProject& project,
    const vehicle_project::VehicleProjectFileLocation& file) {
    const auto* ref = ImportOf(project);
    if (!ref) {
        vehicle_project::WriteVehicleProjectFile(project, file);
        return false;
    }
    (void)vehicle_project::VehicleProjectFilePath(file);
    const auto directory = fs::canonical(file.directory);
    const auto previous = ref->manifest_path;
    const auto* old_directory = std::get_if<fs::path>(&import_origins_.at(previous));
    if (old_directory && *old_directory == directory) {
        vehicle_project::WriteVehicleProjectFile(project, file);
        return false;
    }
    unsigned ordinal = 1;
    auto relative = PackagePath(previous.filename(), ordinal);
    while ((relative != previous && import_origins_.contains(relative)) ||
           fs::exists((directory / relative).parent_path()))
        relative = PackagePath(previous.filename(), ++ordinal);
    WriteImportedPackage(previous, directory / relative);
    auto saved = project;
    ImportOf(saved)->manifest_path = relative;
    vehicle_project::WriteVehicleProjectFile(saved, file);
    ImportOf(project)->manifest_path = relative;
    const auto relocate = [&](auto& history) {
        for (auto& step : history)
            if (auto* row = ImportOf(step.project); row && row->manifest_path == previous)
                row->manifest_path = relative;
    };
    relocate(undo_snapshots_);
    relocate(redo_snapshots_);
    import_origins_.erase(previous);
    import_origins_.emplace(relative, directory);
    return relative != previous;
}
}  // namespace orvd::vehicle_project_editing
