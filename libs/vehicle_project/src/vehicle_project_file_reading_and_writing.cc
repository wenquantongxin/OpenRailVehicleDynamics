#include "orvd/vehicle_project/vehicle_project_file_reading_and_writing.h"

#include <algorithm>
#include <map>
#include <ranges>
#include <set>
#include <stdexcept>
#include <utility>

#include "orvd/configuration/load_resolved_startup_state.h"
#include "orvd/configuration/load_vehicle_contact_record.h"
#include "strict_json.h"
#include "track_cross_section_json.h"
#include "vehicle_contact_record_json_reading_and_writing.h"
#include "vehicle_project_json_reading_and_writing.h"

namespace orvd::vehicle_project {
namespace fs = std::filesystem;
using configuration::strict_json::Json;

struct ProjectFileSources {
    struct Source {
        Json::json_pointer field;
        ProjectFileReference reference;
        std::string import;
        Json value_at_open;
    };
    std::vector<Source> resources;
    struct DefinitionSource {
        std::vector<Source> resources;
        bool has_run;
    };
    std::map<fs::path, DefinitionSource> definitions;
    // A resolved startup also binds its vehicle identifiers and target carriers.
    std::optional<configuration::StartupVehicleBinding> startup_vehicle;
    std::vector<std::pair<std::string, std::string>> startup_carriers;
    bool absent_initial;
    struct Manifest {
        fs::path project_directory;
        fs::path path_at_open;
    };
    std::optional<Manifest> manifest;
};

namespace {
using configuration::strict_json::RequireExactKeys;
using configuration::strict_json::RequireString;

template <class Read>
auto FromFile(const fs::path& file, Read read) {
    try {
        return read();
    } catch (const std::invalid_argument& error) {
        throw std::invalid_argument(file.string() + ": " + error.what());
    }
}

Json ReadJson(const fs::path& file) {
    return configuration::strict_json::ParseStrictJson(
        configuration::strict_json::ReadWholeFile(file, "model document or resource"));
}

ProjectFileReference ReadReference(const Json& value, const std::string& at, const fs::path& file) {
    const bool data_file = value.contains("data_file");
    const char* key = data_file ? "data_file" : "file";
    RequireExactKeys(value, at, {key});
    const fs::path path = RequireString(value.at(key), at + "." + key);
    return {data_file, data_file ? path : (file.parent_path() / path).lexically_normal()};
}

Json WriteReference(const ProjectFileReference& ref, const fs::path& file) {
    if (ref.data_file)
        return {{"data_file", ref.path.generic_string()}};
    return {
        {"file", ref.path.lexically_proximate(fs::absolute(file).parent_path()).generic_string()}};
}

void RequireInstanceName(const std::string& name, const std::string& at,
                         std::set<std::string>& names) {
    if (auto reason = ProjectLocalNameError(name))
        throw std::invalid_argument(at + ".name: " + std::string(*reason));
    if (!names.insert(name).second)
        throw std::invalid_argument(at + ".name: duplicate subsystem instance '" + name + "'");
}

Json EncodeModel(const SubsystemDefinition& definition, const auto& definition_reference) {
    auto model = internal::EncodeSubsystemDefinition(definition);
    internal::ValidateSubsystemNames(model, "$.model");
    auto& instances = model.at("subsystems");
    std::set<std::string> names;
    for (const auto& instance : definition.subsystems) {
        RequireInstanceName(
            instance.name,
            configuration::strict_json::ElementPath("$.model.subsystems", instances.size()), names);
        instances.push_back(
            {{"name", instance.name},
             {"definition", definition_reference(instance)},
             {"initial_values", internal::EncodeSubsystemInitialValues(instance.initial_values)}});
    }
    return model;
}

Json EncodeDocument(const ProjectDocument& document, const fs::path& file) {
    return {
        {"model", EncodeModel(document.model, [&](const SubsystemInstance& instance) {
             return WriteReference(instance.definition, file);
         })},
        {"run", document.run ? internal::EncodeProjectRunSettings(*document.run) : Json(nullptr)}};
}

class DocumentReader {
  public:
    explicit DocumentReader(const fs::path& data_root)
        : data_root_(data_root.empty() ? data_root : fs::absolute(data_root)) {}

    ProjectDocument Read(const fs::path& file) {
        auto json = ReadJson(file);
        RequireExactKeys(json, "$", {"model", "run"});
        active_.insert(fs::weakly_canonical(file));
        ProjectDocument document{ReadModel(json.at("model"), file, "", sources_), {}, {}};
        if (!json.at("run").is_null())
            document.run = ReadRun(json, file);
        sources_.absent_initial = !document.model.initial_state;
        if (!sources_.resources.empty() || !sources_.definitions.empty() ||
            sources_.absent_initial || sources_.manifest) {
            const auto values = EncodeDocument(document, file);
            for (auto& source : sources_.resources)
                source.value_at_open = values.at(source.field);
            document.file_sources = std::make_shared<ProjectFileSources>(std::move(sources_));
        }
        return document;
    }

    std::vector<SubsystemContactDefaults> Append(VehicleProject& project, std::string name,
                                                 ProjectFileReference ref, const fs::path& root_document,
                                                 bool read_defaults) {
        std::set<std::string> names;
        for (const auto& instance : project.subsystems)
            names.insert(instance.name);
        RequireInstanceName(name, "subsystem", names);
        if (!root_document.empty())
            active_.insert(fs::weakly_canonical(root_document));
        if (project.file_sources)
            sources_ = *project.file_sources;
        VisitSubsystemInstances(project, [&](const auto& instance, const std::string&) {
            definitions_.emplace(SubsystemDefinitionPath(instance.definition, data_root_),
                                 instance.model);
        });
        SubsystemInstance added{name, ref, {}, ReadDefinition(ref, name, "definition")};
        std::vector<SubsystemContactDefaults> defaults;
        if (read_defaults)
            CollectContactDefaults(added, name, defaults);
        auto sources = std::make_shared<ProjectFileSources>(std::move(sources_));
        project.subsystems.push_back(std::move(added));
        project.file_sources = std::move(sources);
        return defaults;
    }

    void Reload(VehicleProject& project, const fs::path& document_file,
                std::vector<SubsystemInstance> instances) {
        if (instances.empty())
            return;
        if (!document_file.empty())
            active_.insert(fs::weakly_canonical(document_file));
        for (auto& instance : instances)
            instance.model = ReadDefinition(instance.definition, instance.name, "definition");
        auto sources = project.file_sources ? *project.file_sources : ProjectFileSources{};
        sources.definitions = std::move(sources_.definitions);
        project.file_sources = std::make_shared<ProjectFileSources>(std::move(sources));
        project.subsystems = std::move(instances);
    }

  private:
    fs::path Locate(const ProjectFileReference& ref, const std::string& at) const {
        if (!ref.data_file)
            return ref.path;
        if (data_root_.empty())
            throw std::invalid_argument(at + ".data_file requires a data root");
        return data_root_ / ref.path;
    }

    // Resolve each borrowed resource at its declaring file.
    template <class Load>
    std::optional<fs::path> Expand(Json& object, const char* key, const fs::path& file,
                                   const char* field, const char* import,
                                   ProjectFileSources& sources, Load load) {
        auto item = object.find(key);
        if (item == object.end())
            return {};
        std::string at = "$" + std::string(field);
        std::ranges::replace(at, '/', '.');
        const Json* value = &*item;
        if (*import) {
            if (!value->contains(import))
                return {};
            RequireExactKeys(*value, at, {import});
            value = &value->at(import);
            at += "." + std::string(import);
        } else if (!value->contains("file") && !value->contains("data_file")) {
            return {};
        }
        auto ref = ReadReference(*value, at, file);
        auto resolved = Locate(ref, at);
        *item = FromFile(resolved, [&] { return load(resolved); });
        sources.resources.push_back({Json::json_pointer(field), std::move(ref), import, {}});
        return resolved;
    }

    template <class Decode>
    auto WithResourceLocations(const ProjectFileSources& sources, Decode decode) const {
        try {
            return decode();
        } catch (const std::invalid_argument& error) {
            // A typed field can have come from another file. Keep that file
            // and the precise property when its decoder reports a JSON path.
            const std::string_view message(error.what());
            for (const auto& source : sources.resources | std::views::reverse) {
                std::string prefix = "$" + source.field.to_string();
                std::ranges::replace(prefix, '/', '.');
                if (message.starts_with(prefix))
                    throw std::invalid_argument(Locate(source.reference, prefix).string() + ": " +
                                                error.what());
            }
            throw;
        }
    }

    const configuration::ResolvedStartupState& Startup(const fs::path& path) {
        auto found = startups_.find(path);
        if (found == startups_.end())
            found =
                startups_.emplace(path, configuration::LoadResolvedStartupStateFromJsonFile(path))
                    .first;
        return found->second;
    }

    const configuration::VehicleContactRecord& Contact(const fs::path& path) {
        auto found = contacts_.find(path);
        if (found == contacts_.end())
            found = contacts_.emplace(path, configuration::LoadVehicleContactRecordFromJsonFile(
                                               path, data_root_)).first;
        return found->second;
    }

    std::shared_ptr<const SubsystemDefinition> ReadDefinition(const ProjectFileReference& ref,
                                                              const std::string& address,
                                                              const std::string& at) {
        const auto path = fs::weakly_canonical(Locate(ref, at));
        if (active_.contains(path))
            throw std::invalid_argument(at + ": cyclic subsystem reference at '" + address +
                                        "' to " + path.string());
        if (const auto found = definitions_.find(path); found != definitions_.end())
            return found->second;
        active_.insert(path);
        auto model = FromFile(path, [&] {
            auto json = ReadJson(path);
            RequireExactKeys(json, "$", {"model", "run"});
            ProjectFileSources child_sources{};
            auto definition = ReadModel(json.at("model"), path, address, child_sources);
            sources_.definitions.insert_or_assign(
                path, ProjectFileSources::DefinitionSource{std::move(child_sources.resources),
                                                          !json.at("run").is_null()});
            return std::make_shared<const SubsystemDefinition>(std::move(definition));
        });
        active_.erase(path);
        definitions_.emplace(path, model);
        return model;
    }

    SubsystemDefinition ReadModel(Json& model, const fs::path& file, const std::string& parent,
                                  ProjectFileSources& sources) {
        Expand(model, "vehicle_definition", file, "/model/vehicle_definition", "", sources,
               ReadJson);
        Expand(model, "visual_definition", file, "/model/visual_definition", "", sources, ReadJson);
        Expand(model, "contact_declaration", file, "/model/contact_declaration",
               "from_contact_record", sources, [](const auto& path) {
                   auto record = ReadJson(path);
                   auto declaration = record.find("declaration");
                   if (declaration == record.end() || declaration->is_null())
                       configuration::strict_json::ThrowExpected("$.declaration", "an object");
                   return std::move(*declaration);
               });
        const configuration::ResolvedStartupState* startup = nullptr;
        Expand(model, "initial_state", file, "/model/initial_state", "from_resolved_startup",
               sources, [&](const auto& path) {
                   startup = &Startup(path);
                   sources.startup_vehicle = startup->vehicle_binding;
                   return nullptr;
               });
        auto definition = WithResourceLocations(sources, [&] {
            auto result = internal::DecodeSubsystemDefinition(model, startup);
            internal::ValidateSubsystemNames(model, "$.model");
            return result;
        });
        if (startup) {
            for (std::size_t i = 0; i < startup->wheel_pair_target_support_forces.size(); ++i)
                sources.startup_carriers.emplace_back(
                    startup->wheel_pair_target_support_forces[i].station_reference_body_name,
                    definition.initial_state->contact_carriers[i].carrier_name);
        }
        const auto& instances = model.at("subsystems");
        std::set<std::string> names;
        for (std::size_t i = 0; i < instances.size(); ++i) {
            const std::string at = configuration::strict_json::ElementPath("$.model.subsystems", i);
            const auto& item = instances.at(i);
            RequireExactKeys(item, at, {"name", "definition", "initial_values"});
            const auto name = RequireString(item.at("name"), at + ".name");
            RequireInstanceName(name, at, names);
            auto ref = ReadReference(item.at("definition"), at + ".definition", file);
            auto child = ReadDefinition(ref, SubsystemObjectAddress(parent, name), at + ".definition");
            definition.subsystems.push_back({name, std::move(ref),
                                             internal::DecodeSubsystemInitialValues(
                                                 item.at("initial_values"), at + ".initial_values"),
                                             std::move(child)});
        }
        return definition;
    }

    void ExpandRunContact(Json& contact, const fs::path& file, ProjectFileSources& sources) {
        Expand(contact, "parameters", file, "/run/contact/parameters",
               "from_contact_record", sources, [&](const auto& path) {
                   const auto& record = Contact(path);
                   return configuration::internal::EncodeContactParameters(
                       record.wheel, record.computation, "$.run.contact.parameters");
               });
        Expand(contact, "rail_profile_vertical_datum", file,
               "/run/contact/rail_profile_vertical_datum", "from_resolved_startup", sources,
               [&](const auto& path) {
                   const auto datum =
                       RailProfileVerticalDatum::FromResolvedStartup(Startup(path));
                   return Json{{"rail_profile_identifier", datum.rail_profile_identifier},
                               {"offset_meters", datum.offset_meters}};
               });
    }

    // A composed, runnable definition supplies the wheel its whole assembly uses. A pure
    // definition borrows its defaults from the same typed records as its local declarations.
    void CollectContactDefaults(const SubsystemInstance& instance, const std::string& address,
                                std::vector<SubsystemContactDefaults>& defaults) {
        const auto& model = *instance.model;
        bool has_contact = model.contact_declaration.has_value();
        VisitSubsystemInstances(model, [&](const auto& child, const auto&) {
            has_contact = has_contact || child.model->contact_declaration.has_value();
        });
        if (!has_contact)
            return;
        const auto file = SubsystemDefinitionPath(instance.definition, data_root_);
        const auto& definition = sources_.definitions.at(file);
        if (definition.has_run) {
            auto document = ReadJson(file);
            ProjectFileSources sources{};
            const auto run_file =
                Expand(document, "run", file, "/run", "", sources, ReadJson).value_or(file);
            auto& run = document.at("run");
            if (!run.at("contact").is_null()) {
                auto& contact = run.at("contact");
                ExpandRunContact(contact, run_file, sources);
                auto settings = internal::DecodeProjectContactSettings(contact);
                SubsystemContactDefaults::Parameters parameters{std::move(settings.wheel),
                                                                std::move(settings.computation)};
                defaults.push_back({address, std::move(parameters),
                                    std::move(settings.rail_profile_vertical_datum),
                                    run.at("load_condition_identifier").get<std::string>()});
                return;
            }
        }
        if (model.contact_declaration) {
            SubsystemContactDefaults local{address, {}, {}, {}};
            for (const auto& source : definition.resources) {
                if (source.import == "from_contact_record") {
                    const auto& record = Contact(Locate(source.reference, source.import));
                    local.parameters = SubsystemContactDefaults::Parameters{
                        record.wheel, record.computation};
                } else if (source.import == "from_resolved_startup") {
                    const auto& startup = Startup(Locate(source.reference, source.import));
                    local.rail_datum = RailProfileVerticalDatum::FromResolvedStartup(startup);
                    local.load_condition_identifier = startup.load_condition_identifier;
                }
            }
            defaults.push_back(std::move(local));
        }
        for (const auto& child : model.subsystems)
            CollectContactDefaults(child, SubsystemObjectAddress(address, child.name), defaults);
    }

    ProjectRunSettings ReadRun(Json& document, const fs::path& file) {
        const auto run_file =
            Expand(document, "run", file, "/run", "", sources_, ReadJson).value_or(file);
        auto& run = document.at("run");
        Expand(run, "simulation", run_file, "/run/simulation", "", sources_, ReadJson);
        if (auto track = run.find("track"); track != run.end()) {
            Expand(*track, "geometry", run_file, "/run/track/geometry", "", sources_, ReadJson);
            Expand(*track, "cross_section", run_file, "/run/track/cross_section", "", sources_,
                   [](const fs::path& path) {
                       return configuration::internal::EncodeTrackCrossSection(
                           configuration::LoadTrackCrossSectionFromJsonFile(path), "$");
                   });
        }
        if (auto contact = run.find("contact"); contact != run.end())
            ExpandRunContact(*contact, run_file, sources_);
        auto settings = WithResourceLocations(
            sources_, [&] { return internal::DecodeProjectRunSettings(run); });
        if (settings.track) {
            if (auto* source = std::get_if<ImportedIrregularity>(&settings.track->irregularity)) {
                if (run_file != file)
                    source->manifest_path = (run_file.parent_path() / source->manifest_path)
                                                .lexically_normal()
                                                .lexically_proximate(file.parent_path());
                sources_.manifest =
                    ProjectFileSources::Manifest{file.parent_path(), source->manifest_path};
            }
        }
        return settings;
    }

    fs::path data_root_;
    std::set<fs::path> active_;
    std::map<fs::path, std::shared_ptr<const SubsystemDefinition>> definitions_;
    std::map<fs::path, configuration::ResolvedStartupState> startups_;
    std::map<fs::path, configuration::VehicleContactRecord> contacts_;
    ProjectFileSources sources_{};
};
}  // namespace

ProjectDocument ReadProjectDocument(const fs::path& path, const fs::path& data_root) {
    return FromFile(path, [&] { return DocumentReader(data_root).Read(fs::absolute(path)); });
}

fs::path SubsystemDefinitionPath(const ProjectFileReference& reference, const fs::path& data_root) {
    return fs::weakly_canonical(reference.data_file ? data_root / reference.path : reference.path);
}

void ReloadSubsystemDefinitions(VehicleProject& project, const fs::path& document_file,
                                const fs::path& data_root) {
    DocumentReader(data_root).Reload(project, document_file, project.subsystems);
}

bool RedirectSubsystemDefinition(VehicleProject& project, const fs::path& original,
                                 const fs::path& copy, const fs::path& data_root) {
    auto instances = project.subsystems;
    bool changed = false;
    for (auto& instance : instances) {
        if (SubsystemDefinitionPath(instance.definition, data_root) == original) {
            instance.definition = {false, copy};
            changed = true;
        }
    }
    if (changed)
        DocumentReader(data_root).Reload(project, {}, std::move(instances));
    return changed;
}

std::vector<SubsystemContactDefaults> AppendSubsystemFromFile(
    VehicleProject& project, std::string name, ProjectFileReference definition,
    const fs::path& root_document, const fs::path& data_root, bool read_contact_defaults) {
    return DocumentReader(data_root).Append(project, std::move(name), std::move(definition),
                                            root_document, read_contact_defaults);
}

namespace {
bool StartupBindingMatches(const SubsystemDefinition& model, const ProjectFileSources& sources) {
    const auto& mechanical = model.vehicle_definition;
    const auto same_carrier_binding = [&](const auto& binding) {
        if (!model.contact_declaration)
            return false;
        const auto& carriers = model.contact_declaration->carriers;
        const auto row =
            std::ranges::find(carriers, binding.first,
                              &configuration::VehicleContactCarrierDeclaration::body_name);
        return row != carriers.end() && row->carrier_name == binding.second;
    };
    return !sources.startup_vehicle ||
           (*sources.startup_vehicle ==
                configuration::StartupVehicleBinding{
                    mechanical.vehicle_name, mechanical.mechanical_definition_identifier} &&
            std::ranges::all_of(sources.startup_carriers, same_carrier_binding));
}

bool ResourceMatches(const Json& value, const ProjectFileSources::Source& source,
                     bool startup_usable) {
    return value.contains(source.field) && value.at(source.field) == source.value_at_open &&
           (source.field != Json::json_pointer("/model/initial_state") || startup_usable);
}

void WriteResourceReference(Json& value, const ProjectFileSources::Source& source, Json reference) {
    value.at(source.field) = source.import.empty() ? std::move(reference)
                                                   : Json{{source.import, std::move(reference)}};
}

void WriteDocument(const ProjectDocument& document, const fs::path& path, bool saving_definition) {
    auto value = EncodeDocument(document, path);
    if (const auto& sources = document.file_sources) {
        const bool startup_usable = StartupBindingMatches(document.model, *sources);
        const auto target_directory = fs::absolute(path).parent_path();
        const bool relocate_manifest =
            sources->manifest && target_directory != sources->manifest->project_directory;
        for (const auto& source : sources->resources) {
            // A saved project owns the wheel points. Save As also installs its imported package.
            if (!saving_definition &&
                (source.field == Json::json_pointer("/run/contact/parameters") ||
                 (source.field == Json::json_pointer("/run") &&
                  (document.run->contact || relocate_manifest))))
                continue;
            if (ResourceMatches(value, source, startup_usable))
                WriteResourceReference(value, source, WriteReference(source.reference, path));
        }
        const Json::json_pointer manifest("/run/track/irregularity/manifest_path");
        if (relocate_manifest && saving_definition && value.contains(manifest) &&
            value.at(manifest) == sources->manifest->path_at_open.generic_string()) {
            const auto original =
                sources->manifest->project_directory / sources->manifest->path_at_open;
            value.at(manifest) =
                original.lexically_normal().lexically_proximate(target_directory).generic_string();
        }
    }
    auto pending = path;
    pending += ".pending";
    configuration::strict_json::WriteJsonFile(pending, value, 2);
    fs::rename(pending, path);
}

class SnapshotWriter {
  public:
    SnapshotWriter(fs::path directory, const fs::path& data_root, const ProjectFileSources* sources)
        : directory_(std::move(directory)), data_root_(data_root), sources_(sources) {}

    void Write(const SubsystemDefinition& model, const ProjectRunSettings& run,
               const fs::path& file) {
        Json document{{"model", Model(model, file)}, {"run", nullptr}};
        if (sources_) {
            const bool startup_usable = StartupBindingMatches(model, *sources_);
            for (const auto& source : sources_->resources)
                if (source.field.parent_pointer() == Json::json_pointer("/model") &&
                    ResourceMatches(document, source, startup_usable))
                    WriteResource(document, source, file);
        }
        document["run"] = internal::EncodeProjectRunSettings(run);
        configuration::strict_json::WriteJsonFile(file, document, 2);
    }

  private:
    fs::path Source(const ProjectFileReference& ref) const {
        return ref.data_file ? data_root_ / ref.path : ref.path;
    }

    // Each canonical source has one location, including when reached through a different base.
    fs::path Bundle(const fs::path& source, const char* folder, std::map<fs::path, fs::path>& files,
                    const auto& write) {
        const auto [it, added] = files.try_emplace(source);
        if (added) {
            it->second = directory_ / folder /
                         (std::to_string(files.size()) + "-" + source.filename().string());
            fs::create_directories(it->second.parent_path());
            write(it->second);
        }
        return it->second;
    }

    fs::path CopyResource(const fs::path& source) {
        const auto canonical = fs::canonical(source);
        return Bundle(canonical, "resources", resources_,
                      [&](const auto& path) { fs::copy_file(canonical, path); });
    }

    Json Reference(bool data_file, const fs::path& target, const fs::path& file) const {
        return WriteReference({data_file, data_file ? target.lexically_relative(directory_) : target},
                              file);
    }

    void WriteResource(Json& document, const ProjectFileSources::Source& source,
                       const fs::path& file) {
        const auto& ref = source.reference;
        const auto target = CopyResource(Source(ref));
        WriteResourceReference(document, source, Reference(ref.data_file, target, file));
    }

    Json Model(const SubsystemDefinition& model, const fs::path& file) {
        return EncodeModel(model, [&](const SubsystemInstance& instance) {
            const auto source = fs::canonical(Source(instance.definition));
            const auto target = Bundle(source, "definitions", definitions_, [&](const auto& child) {
                Json document{{"model", Model(*instance.model, child)}, {"run", nullptr}};
                if (sources_) {
                    for (const auto& resource : sources_->definitions.at(source).resources)
                        WriteResource(document, resource, child);
                }
                configuration::strict_json::WriteJsonFile(child, document, 2);
            });
            return Reference(instance.definition.data_file, target, file);
        });
    }

    fs::path directory_;
    const fs::path& data_root_;
    const ProjectFileSources* sources_;
    std::map<fs::path, fs::path> definitions_, resources_;
};
}  // namespace

void WriteProjectDocument(const ProjectDocument& document, const fs::path& path) {
    WriteDocument(document, path, true);
}

VehicleProject ReadVehicleProjectFile(const VehicleProjectFileLocation& location,
                                      const fs::path& data_root) {
    const auto path = VehicleProjectFilePath(location);
    auto document = ReadProjectDocument(path, data_root);
    if (!document.run)
        throw std::invalid_argument(path.string() +
                                    ": $.run: open a runnable project with run settings");
    return EditableProject(std::move(document));
}

VehicleProject EditableProject(ProjectDocument document) {
    auto& model = document.model;
    VehicleProject project{.vehicle_definition = std::move(model.vehicle_definition),
                           .initial_state =
                               std::move(model.initial_state).value_or(ProjectInitialState{}),
                           .simulation = document.run ? std::move(document.run->simulation)
                                                      : configuration::SimulationSettings{0, 0, 0, {}},
                           .element_groups = std::move(model.element_groups),
                           .visual_definition = std::move(model.visual_definition),
                           .file_sources = std::move(document.file_sources),
                           .subsystems = std::move(model.subsystems)};
    if (document.run) {
        auto& run = *document.run;
        project.gravitational_acceleration_meters_per_second_squared =
            run.gravitational_acceleration_meters_per_second_squared;
        project.track = std::move(run.track);
        project.initial_state.load_condition_identifier = std::move(run.load_condition_identifier);
    }
    if (model.contact_declaration && document.run && document.run->contact) {
        auto& contact = *document.run->contact;
        project.contact_record = ProjectContactRecord{
            {std::move(*model.contact_declaration), std::move(contact.wheel),
             std::move(contact.computation)},
            std::move(contact.rail_profile_vertical_datum)};
    } else if (model.contact_declaration) {
        project.unpaired_contact = std::move(*model.contact_declaration);
    } else if (document.run && document.run->contact) {
        project.unpaired_contact = std::move(*document.run->contact);
    }
    return project;
}

SubsystemDefinition ProjectModel(const VehicleProject& project) {
    SubsystemDefinition model{project.vehicle_definition, {}, project.visual_definition,
                              project.initial_state, project.element_groups, project.subsystems};
    if (project.file_sources && project.file_sources->absent_initial) {
        auto& state = *model.initial_state;
        state.load_condition_identifier.clear();
        if (state == ProjectInitialState{})
            model.initial_state.reset();
    }
    if (const auto* declaration = RootContactDeclaration(project))
        model.contact_declaration = *declaration;
    return model;
}

std::optional<ProjectContactSettings> RootContactSettings(const VehicleProject& project) {
    if (const auto* wheel = RootWheelSettings(project))
        return ProjectContactSettings{*wheel, *RootContactComputation(project), *RootRailDatum(project)};
    return std::nullopt;
}

ProjectRunSettings ProjectRun(const VehicleProject& project, double gravity) {
    return {gravity, project.initial_state.load_condition_identifier, project.track,
            RootContactSettings(project), project.simulation};
}

void WriteVehicleProjectFile(const VehicleProject& project,
                             const VehicleProjectFileLocation& location) {
    const auto path = VehicleProjectFilePath(location);
    if (!project.gravitational_acceleration_meters_per_second_squared)
        throw std::invalid_argument(
            "$.run.gravitational_acceleration_meters_per_second_squared cannot be written: the "
            "project states no gravitational acceleration");
    WriteDocument({ProjectModel(project),
                   ProjectRun(project, *project.gravitational_acceleration_meters_per_second_squared),
                   project.file_sources}, path, false);
}

void WriteFrozenVehicleProjectFile(const VehicleProject& project,
                                   const VehicleProjectFileLocation& location,
                                   const fs::path& data_root) {
    const auto file = fs::absolute(VehicleProjectFilePath(location));
    const auto run = ProjectRun(project, project.gravitational_acceleration_meters_per_second_squared.value());
    SnapshotWriter(file.parent_path(), data_root, project.file_sources.get())
        .Write(ProjectModel(project), run, file);
}

}  // namespace orvd::vehicle_project
