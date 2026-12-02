#include <system_error>

#include "configuration_identifier_validation.h"
#include "orvd/vehicle_project/vehicle_project_file_reading_and_writing.h"
#include "orvd/vehicle_project_editing/vehicle_project_editing_session.h"
#include "track_irregularity_package.h"

namespace orvd::vehicle_project_editing {
namespace fs = std::filesystem;
using vehicle_project::ImportedIrregularity;
using vehicle_project::LibraryIrregularity;

namespace {
auto* ImportOf(auto& project) {
    return project.track ? std::get_if<ImportedIrregularity>(&project.track->irregularity)
                         : nullptr;
}
fs::path PackagePath(const fs::path& filename, unsigned ordinal) {
    auto folder = filename.stem().string() + "_data";
    if (ordinal > 1)
        folder += "_" + std::to_string(ordinal);
    return fs::path(configuration::internal::kProjectImportsDirectory) / folder / filename;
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
    if (!project_.track)
        throw std::invalid_argument("track irregularity requires a project with a line");
    auto edited = project_;
    edited.track->irregularity = std::move(source);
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

void VehicleProjectEditingSession::ImportIrregularity(configuration::TrackIrregularityData data) {
    // Finish the same spline construction as a file load before adopting the import.
    (void)data.MakeField();
    const fs::path filename = data.identifier + ".json";
    unsigned ordinal = 1;
    auto ref = PackagePath(filename, ordinal);
    while (import_origins_.contains(ref))
        ref = PackagePath(filename, ++ordinal);
    SetIrregularity(ImportedIrregularity{ref});
    import_origins_.emplace(
        ref, std::make_shared<const configuration::TrackIrregularityData>(std::move(data)));
}

std::optional<configuration::TrackIrregularityData> VehicleProjectEditingSession::ReadIrregularity()
    const {
    const auto& source = project_.track->irregularity;
    if (const auto* lib = std::get_if<LibraryIrregularity>(&source))
        return configuration::ReadLibraryIrregularity(data_root_, lib->identifier);
    if (const auto* ref = std::get_if<ImportedIrregularity>(&source)) {
        const auto& origin = import_origins_.at(ref->manifest_path);
        if (const auto* directory = std::get_if<fs::path>(&origin))
            return configuration::internal::ReadImportedIrregularity(*directory,
                                                                     ref->manifest_path);
        return *std::get<std::shared_ptr<const configuration::TrackIrregularityData>>(origin);
    }
    return std::nullopt;
}

bool VehicleProjectEditingSession::WriteProjectWithImports(
    vehicle_project::VehicleProject& project,
    const vehicle_project::VehicleProjectFileLocation& file) {
    const auto* ref = ImportOf(project);
    if (!ref) {
        vehicle_project::WriteVehicleProjectFile(project, file);
        return false;
    }
    const auto previous = ref->manifest_path;
    const auto& origin = import_origins_.at(previous);
    const auto* old_directory = std::get_if<fs::path>(&origin);
    const auto directory = fs::weakly_canonical(fs::absolute(file.directory));
    if (old_directory && *old_directory == directory) {
        vehicle_project::WriteVehicleProjectFile(project, file);
        return false;
    }
    // A new immutable package cannot change a project already saved beside it.
    // Publish the complete directory, then the project document that names it.
    if (!fs::is_directory(directory))
        throw std::runtime_error("project directory does not exist: " + directory.string());
    fs::create_directories(configuration::internal::ProjectImportsDirectory(directory));
    fs::path relative, destination, pending;
    for (unsigned ordinal = 1;; ++ordinal) {
        relative = PackagePath(previous.filename(), ordinal);
        destination = (directory / relative).parent_path();
        pending = destination;
        pending += ".pending";
        if ((relative == previous || !import_origins_.contains(relative)) &&
            !fs::exists(destination) && fs::create_directory(pending)) {
            if (!fs::exists(destination))
                break;
            fs::remove(pending);
        }
    }
    bool published = false;
    try {
        const auto manifest = pending / relative.filename();
        if (old_directory)
            configuration::internal::CopyTrackIrregularityPackage(*old_directory, previous,
                                                                  manifest);
        else
            configuration::internal::WriteTrackIrregularityPackage(
                *std::get<std::shared_ptr<const configuration::TrackIrregularityData>>(origin),
                manifest);
        fs::rename(pending, destination);
        published = true;
        auto saved = project;
        ImportOf(saved)->manifest_path = relative;
        vehicle_project::WriteVehicleProjectFile(saved, file);
    } catch (...) {
        std::error_code ignored;
        fs::remove_all(published ? destination : pending, ignored);
        throw;
    }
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
