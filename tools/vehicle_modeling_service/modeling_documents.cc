#include "modeling_documents.h"

#include "orvd/vehicle_project/vehicle_project_element_kind_records.h"
#include "orvd/vehicle_project/vehicle_project_file_reading_and_writing.h"

namespace orvd::modeling_service {
namespace {
namespace fs = std::filesystem;
using namespace vehicle_project;
using vehicle_project_editing::InstanceSubject;
using vehicle_project_editing::PropertySubject;

std::string DocumentName(const fs::path& file) {
    std::string name = file.stem().string();
    constexpr std::string_view suffix = ".vehicle_project";
    if (name.ends_with(suffix))
        name.resize(name.size() - suffix.size());
    return name;
}

std::string ParentAddress(const std::string& address) {
    const auto separator = address.rfind('/');
    return separator == address.npos ? std::string{} : address.substr(0, separator);
}

std::optional<PropertySubject> ExistingSelection(const VehicleProject& parent,
                                                 const PropertySubject& selected) {
    const auto* element = std::get_if<ElementReference>(&selected);
    const std::string path = element ? ParentAddress(element->name)
                                     : std::get<InstanceSubject>(selected).path;
    const auto* children = &parent.subsystems;
    std::optional<PropertySubject> nearest;
    std::size_t start = 0;
    while (start < path.size()) {
        const auto end = path.find('/', start);
        const auto segment = path.substr(start, end - start);
        const auto instance = std::ranges::find(*children, segment, &SubsystemInstance::name);
        if (instance == children->end())
            return nearest;
        nearest = InstanceSubject{path.substr(0, end)};
        if (end == path.npos) {
            if (element && ContainsElement(*instance->model,
                                           {element->kind, element->name.substr(path.size() + 1)}))
                return selected;
            return nearest;
        }
        children = &instance->model->subsystems;
        start = end + 1;
    }
    return nearest;
}

}  // namespace

void ModelingDocuments::OpenRoot(Session root) {
    root_ = std::move(root);
    visits_.clear();
    definitions_.clear();
}

ModelingDocuments::Session* ModelingDocuments::Current() {
    if (InDefinition())
        return &definitions_.at(visits_.back().file).editor;
    return root_ ? &*root_ : nullptr;
}

const ModelingDocuments::Session& ModelingDocuments::Parent() const {
    return visits_.size() == 1 ? *root_ : definitions_.at(visits_[visits_.size() - 2].file).editor;
}

bool ModelingDocuments::ReadOnly() const {
    return InDefinition() && visits_.back().read_only;
}

bool ModelingDocuments::CanCopy() const {
    return ReadOnly() && !visits_.back().instance.contains('/') &&
           (visits_.size() == 1 || !visits_[visits_.size() - 2].read_only);
}

std::optional<std::string> ModelingDocuments::OwnerName() const {
    const std::string owner = ParentAddress(visits_.back().instance);
    if (owner.empty())
        return std::nullopt;
    return DocumentName(SubsystemInstanceAt(Parent().project().subsystems, owner).definition.path);
}

std::vector<std::string> ModelingDocuments::Parents() const {
    std::vector<std::string> names{
        RootFile() ? RootFile()->name : root_->project().vehicle_definition.vehicle_name};
    for (std::size_t i = 0; i + 1 < visits_.size(); ++i)
        names.push_back(DocumentName(visits_[i].file));
    return names;
}

std::string ModelingDocuments::Name() const {
    return DocumentName(visits_.back().file);
}

void ModelingDocuments::OpenFile(const Path& file) {
    if (definitions_.contains(file))
        return;
    Session editor(ReadProjectDocument(file, data_root_), file, data_root_);
    definitions_.emplace(file, Definition{editor, std::move(editor)});
}

std::optional<PropertySubject> ModelingDocuments::OpenDefinition(const Subject& subject) {
    const auto* element = std::get_if<ElementReference>(&subject);
    const std::string instance =
        element ? ParentAddress(element->name) : std::get<InstanceSubject>(subject).path;
    const auto& reference =
        SubsystemInstanceAt(Current()->project().subsystems, instance).definition;
    const auto file = SubsystemDefinitionPath(reference, data_root_);
    const auto in_library =
        file.lexically_relative(fs::weakly_canonical(data_root_ / "vehicle_library"));
    const bool read_only =
        reference.data_file || (!in_library.empty() && *in_library.begin() != "..");
    std::optional<Subject> local;
    if (element)
        local = ElementReference{element->kind, element->name.substr(instance.size() + 1)};
    OpenFile(file);
    visits_.push_back({file, instance, subject, local, read_only});
    return local;
}

std::optional<PropertySubject> ModelingDocuments::OpenOwner() {
    const auto visit = visits_.back();
    const auto owner = ParentAddress(visit.instance);
    visits_.pop_back();
    OpenDefinition(InstanceSubject{owner});
    visits_.back().parent_subject = visit.parent_subject;
    return InstanceSubject{visit.instance.substr(owner.size() + 1)};
}

void ModelingDocuments::Save() {
    if (ReadOnly())
        throw std::invalid_argument("Library definitions are read-only. 库定义只读。");
    auto& editor = *Current();
    editor.SaveVehicleProject();
    if (!InDefinition())
        return;
    const auto file = visits_.back().file;
    definitions_.at(file).saved = editor;
    root_->RefreshDefinition(file);
    for (auto& [path, definition] : definitions_) {
        if (path != file) {
            definition.editor.RefreshDefinition(file);
            definition.saved.RefreshDefinition(file);
        }
    }
}

std::optional<PropertySubject> ModelingDocuments::Return(std::string_view action) {
    const auto visit = visits_.back();
    if (action == "save")
        Save();
    else if (action == "discard") {
        auto& document = definitions_.at(visit.file);
        document.editor = document.saved;
    }
    visits_.pop_back();
    return ExistingSelection(Current()->project(), visit.parent_subject);
}

std::optional<PropertySubject> ModelingDocuments::Copy(const VehicleProjectFileLocation& location) {
    if (!CanCopy())
        throw std::invalid_argument("open the definition that owns this reference to save a copy");
    const auto file = DefinitionCopyFilePath(
        {RootFile() ? RootFile()->directory : location.directory, location.name});
    fs::create_directories(file.parent_path());
    const auto copy = fs::weakly_canonical(file);
    if (fs::exists(copy))
        throw std::invalid_argument("a definition named '" + location.name + "' already exists");
    auto& visit = visits_.back();
    Current()->WriteDefinitionCopy(copy);
    auto& parent = visits_.size() == 1 ? *root_
                                       : definitions_.at(visits_[visits_.size() - 2].file).editor;
    parent.RedirectDefinition(visit.file, copy);
    OpenFile(copy);
    visit.file = copy;
    visit.read_only = false;
    return visit.local_subject;
}

}  // namespace orvd::modeling_service
