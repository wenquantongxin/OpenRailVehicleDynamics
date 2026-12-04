#pragma once

#include "orvd/vehicle_project_editing/vehicle_project_editing_session.h"

namespace orvd::modeling_service {

// Each open document owns its draft and history. Navigation records the instance
// through which the user entered, so returning can restore the parent selection.
class ModelingDocuments {
  public:
    using Session = vehicle_project_editing::VehicleProjectEditingSession;
    using Subject = vehicle_project_editing::PropertySubject;
    using Path = std::filesystem::path;

    explicit ModelingDocuments(Path data_root) : data_root_(std::move(data_root)) {}
    void OpenRoot(Session root);
    Session* Current();
    [[nodiscard]] bool InDefinition() const { return !visits_.empty(); }
    [[nodiscard]] bool ReadOnly() const;
    [[nodiscard]] bool CanCopy() const;
    [[nodiscard]] std::optional<std::string> OwnerName() const;
    [[nodiscard]] std::vector<std::string> Parents() const;
    [[nodiscard]] std::string Name() const;
    [[nodiscard]] const auto& RootFile() const { return root_->associated_file(); }

    std::optional<Subject> OpenDefinition(const Subject& subject);
    std::optional<Subject> OpenOwner();
    std::optional<Subject> Return(std::string_view action);
    void Save();
    std::optional<Subject> Copy(const vehicle_project::VehicleProjectFileLocation& location);

  private:
    struct Definition {
        Session editor;
        Session saved;
    };
    struct Visit {
        Path file;
        std::string instance;
        Subject parent_subject;
        std::optional<Subject> local_subject;
        bool read_only;
    };
    void OpenFile(const Path& file);
    [[nodiscard]] const Session& Parent() const;
    std::optional<Session> root_;
    std::map<Path, Definition> definitions_;
    std::vector<Visit> visits_;
    Path data_root_;
};

}  // namespace orvd::modeling_service
