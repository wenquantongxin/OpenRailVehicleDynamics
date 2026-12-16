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
#include "vehicle_project_initial_state_fields.h"
#include "orvd/vehicle_project/vehicle_project_element_kind_records.h"

namespace orvd::vehicle_project {
namespace fs = std::filesystem;
using configuration::strict_json::Json;

struct ProjectFileSources {
    struct Source {
        Json::json_pointer field;
        ProjectFileReference reference;
        std::string import;
        Json value_at_open;
        bool has_local_value{};
    };
    std::vector<Source> resources;
    struct ManifestInstance {
        ProjectFileReference reference;
        Json initial_values;
        Json model_at_open;
    };
    std::map<std::string, ManifestInstance> instances;
    // A resolved startup also binds its vehicle identifiers and target carriers.
    std::optional<configuration::StartupVehicleBinding> startup_vehicle;
    std::vector<std::pair<std::string, std::string>> startup_carriers;
    bool absent_initial{};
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
    const auto path = configuration::strict_json::ReadFileReferencePath(value, at, key);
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

Json EncodeModel(const SubsystemDefinition& definition) {
    auto model = internal::EncodeSubsystemDefinition(definition);
    internal::ValidateSubsystemNames(model, "$.model");
    auto& instances = model.at("subsystems");
    std::set<std::string> names;
    for (const auto& instance : definition.subsystems) {
        RequireInstanceName(instance.name,
            configuration::strict_json::ElementPath("$.model.subsystems", instances.size()), names);
        instances.push_back({{"name", instance.name}, {"model", EncodeModel(instance.model)}});
    }
    return model;
}

Json EncodeDocument(const ProjectDocument& document) {
    return {{"model", EncodeModel(document.model)},
            {"run", document.run ? internal::EncodeProjectRunSettings(*document.run) : Json(nullptr)}};
}

class DocumentReader {
  public:
    DocumentReader(const fs::path& data_root, const fs::path& examples_root)
        : data_root_(data_root.empty() ? data_root : fs::absolute(data_root)),
          examples_root_(examples_root.empty() ? examples_root : fs::weakly_canonical(examples_root)) {}

    ProjectDocument Read(const fs::path& file, std::vector<SubsystemContactDefaults>* defaults) {
        auto json = ReadJson(file);
        RequireExactKeys(json, "$", {"model", "run"});
        active_.insert(fs::weakly_canonical(file));
        ProjectDocument document{ReadModel(json.at("model"), file, "", sources_), {}, {}};
        if (!json.at("run").is_null())
            document.run = ReadRun(json, file);
        if (defaults)
            CollectContactDefaults(document.model, sources_, document.run.has_value(),
                                   file, {}, *defaults);
        sources_.absent_initial = !document.model.initial_state;
        if (!sources_.resources.empty() || !sources_.instances.empty() ||
            sources_.absent_initial || sources_.manifest) {
            const auto values = EncodeDocument(document);
            for (auto& source : sources_.resources)
                source.value_at_open = values.at(source.field);
            document.file_sources = std::make_shared<ProjectFileSources>(std::move(sources_));
        }
        return document;
    }

    std::vector<SubsystemContactDefaults> Append(std::vector<SubsystemInstance>& instances,
                                                 std::string name, const std::string& owner,
                                                 ProjectFileReference ref, bool read_defaults) {
        std::set<std::string> names;
        for (const auto& instance : instances)
            names.insert(instance.name);
        RequireInstanceName(name, "subsystem", names);
        const auto address = SubsystemObjectAddress(owner, name);
        const auto& source = ReadDefinition(ref, address, "definition");
        std::vector<SubsystemContactDefaults> defaults;
        if (read_defaults)
            CollectContactDefaults(source.model, source.sources, source.has_run, Locate(ref, "definition"),
                                   address, defaults);
        instances.push_back({std::move(name), source.model});
        return defaults;
    }

  private:
    struct DefinitionInput {
        SubsystemDefinition model;
        ProjectFileSources sources;
        bool has_run;
    };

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
        const bool local_value = *import && std::string_view(field).starts_with("/model/") &&
                                 value->contains("value");
        if (*import) {
            if (!value->contains(import))
                return {};
            if (local_value)
                RequireExactKeys(*value, at, {import, "value"});
            else
                RequireExactKeys(*value, at, {import});
            value = &value->at(import);
            at += "." + std::string(import);
        } else if (!value->contains("file") && !value->contains("data_file")) {
            return {};
        }
        auto ref = ReadReference(*value, at, file);
        auto resolved = Locate(ref, at);
        Json expanded = local_value ? std::move(item->at("value"))
                                    : FromFile(resolved, [&] { return load(resolved); });
        *item = std::move(expanded);
        sources.resources.push_back({Json::json_pointer(field), std::move(ref), import, {}, local_value});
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
                if (source.has_local_value)
                    continue;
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
        if (found == contacts_.end()) {
            const auto relative = fs::weakly_canonical(path).lexically_relative(examples_root_);
            const bool example = !relative.empty() && *relative.begin() != "..";
            found = contacts_.emplace(path, configuration::LoadVehicleContactRecordFromJsonFile(
                                               path, example ? examples_root_ : data_root_)).first;
        }
        return found->second;
    }

    const DefinitionInput& ReadDefinition(const ProjectFileReference& ref,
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
            return DefinitionInput{std::move(definition), std::move(child_sources),
                                   !json.at("run").is_null()};
        });
        active_.erase(path);
        return definitions_.emplace(path, std::move(model)).first->second;
    }

    SubsystemDefinition ReadModel(Json& model, const fs::path& file, const std::string& parent,
                                  ProjectFileSources& sources) {
        const auto mechanical_file =
            Expand(model, "vehicle_definition", file, "/model/vehicle_definition", "", sources,
                   ReadJson).value_or(file);
        Expand(model, "visual_definition", file, "/model/visual_definition", "", sources, ReadJson);
        Expand(model, "wheel_rail_contact_declaration", file, "/model/wheel_rail_contact_declaration",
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
            auto result = internal::DecodeSubsystemDefinition(model, startup, mechanical_file);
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
            const bool embedded = item.contains("model");
            if (embedded)
                RequireExactKeys(item, at, {"name", "model"});
            else
                RequireExactKeys(item, at, {"name", "definition", "initial_values"});
            const auto name = RequireString(item.at("name"), at + ".name");
            RequireInstanceName(name, at, names);
            const auto address = SubsystemObjectAddress(parent, name);
            if (embedded) {
                auto child = item.at("model");
                ProjectFileSources child_sources;
                definition.subsystems.push_back({name, ReadModel(child, file, address, child_sources)});
            } else {
                auto ref = ReadReference(item.at("definition"), at + ".definition", file);
                auto child = ReadDefinition(ref, address, at + ".definition").model;
                const auto& values = item.at("initial_values");
                internal::ApplyManifestInitialValues(child, values, address, at + ".initial_values");
                sources.instances.emplace(name, ProjectFileSources::ManifestInstance{
                    std::move(ref), values, EncodeModel(child)});
                definition.subsystems.push_back({name, std::move(child)});
            }
        }
        return definition;
    }

    void ExpandRunContact(Json& contact, const fs::path& file, ProjectFileSources& sources) {
        Expand(contact, "parameters", file, "/run/wheel_rail_contact/parameters",
               "from_contact_record", sources, [&](const auto& path) {
                   const auto& record = Contact(path);
                   return configuration::internal::EncodeContactParameters(
                       record.wheel, record.computation, "$.run.wheel_rail_contact.parameters");
               });
        Expand(contact, "rail_profile_vertical_datum", file,
               "/run/wheel_rail_contact/rail_profile_vertical_datum", "from_resolved_startup", sources,
               [&](const auto& path) {
                   const auto datum =
                       RailProfileVerticalDatum::FromResolvedStartup(Startup(path));
                   return Json{{"rail_profile_identifier", datum.rail_profile_identifier},
                               {"offset_meters", datum.offset_meters}};
               });
    }

    // A composed, runnable definition supplies the wheel its whole assembly uses. A pure
    // definition borrows its defaults from the same typed records as its local declarations.
    void CollectContactDefaults(const SubsystemDefinition& model, const ProjectFileSources& sources,
                                bool has_run, const fs::path& file,
                                const std::string& address,
                                std::vector<SubsystemContactDefaults>& defaults) {
        bool has_contact = model.wheel_rail_contact_declaration.has_value();
        VisitSubsystemInstances(model, [&](const auto& child, const auto&) {
            has_contact = has_contact || child.model.wheel_rail_contact_declaration.has_value();
        });
        if (!has_contact)
            return;
        if (has_run) {
            auto document = ReadJson(file);
            ProjectFileSources run_sources{};
            const auto run_file =
                Expand(document, "run", file, "/run", "", run_sources, ReadJson).value_or(file);
            auto& run = document.at("run");
            if (!run.at("wheel_rail_contact").is_null()) {
                auto& contact = run.at("wheel_rail_contact");
                ExpandRunContact(contact, run_file, run_sources);
                auto settings = internal::DecodeProjectContactSettings(contact);
                SubsystemContactDefaults::Parameters parameters{std::move(settings.wheel),
                                                                std::move(settings.computation)};
                defaults.push_back({address, std::move(parameters),
                                    std::move(settings.rail_profile_vertical_datum),
                                    run.at("load_condition_identifier").get<std::string>()});
                return;
            }
        }
        if (model.wheel_rail_contact_declaration) {
            SubsystemContactDefaults local{address, {}, {}, {}};
            for (const auto& resource : sources.resources) {
                if (resource.import == "from_contact_record") {
                    const auto& record = Contact(Locate(resource.reference, resource.import));
                    local.parameters = SubsystemContactDefaults::Parameters{
                        record.wheel, record.computation};
                } else if (resource.import == "from_resolved_startup") {
                    const auto& startup = Startup(Locate(resource.reference, resource.import));
                    local.rail_datum = RailProfileVerticalDatum::FromResolvedStartup(startup);
                    local.load_condition_identifier = startup.load_condition_identifier;
                }
            }
            defaults.push_back(std::move(local));
        }
        for (const auto& child : model.subsystems) {
            auto origin = sources.instances.find(child.name);
            if (origin == sources.instances.end())
                continue;
            const auto path = Locate(origin->second.reference, "definition");
            const auto& definition = definitions_.at(fs::weakly_canonical(path));
            CollectContactDefaults(definition.model, definition.sources, definition.has_run, path,
                                   SubsystemObjectAddress(address, child.name), defaults);
        }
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
        if (auto contact = run.find("wheel_rail_contact"); contact != run.end())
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

    fs::path data_root_, examples_root_;
    std::set<fs::path> active_;
    std::map<fs::path, DefinitionInput> definitions_;
    std::map<fs::path, configuration::ResolvedStartupState> startups_;
    std::map<fs::path, configuration::VehicleContactRecord> contacts_;
    ProjectFileSources sources_{};
};

void ChangeManifestInstance(std::shared_ptr<const ProjectFileSources>& sources,
                            const std::string& name, const std::string* replacement) {
    if (!sources || !sources->instances.contains(name))
        return;
    auto edited = std::make_shared<ProjectFileSources>(*sources);
    auto row = edited->instances.extract(name);
    if (replacement) {
        row.key() = *replacement;
        edited->instances.insert(std::move(row));
    }
    sources = std::move(edited);
}
}  // namespace

ProjectDocument ReadProjectDocument(const fs::path& path, const fs::path& data_root,
                                    const fs::path& examples_root,
                                    std::vector<SubsystemContactDefaults>* defaults) {
    return FromFile(path, [&] {
        return DocumentReader(data_root, examples_root).Read(fs::absolute(path), defaults);
    });
}

void RenameSubsystemInstance(VehicleProject& project, const std::string& name,
                             const std::string& replacement) {
    auto& instance = SubsystemInstanceAt(project.subsystems, name);
    ChangeManifestInstance(project.file_sources, name, &replacement);
    instance.name = replacement;
}

void EraseSubsystemInstance(VehicleProject& project, const std::string& name) {
    ChangeManifestInstance(project.file_sources, name, nullptr);
    std::erase_if(project.subsystems, [&](const auto& instance) { return instance.name == name; });
}

void ApplyDeclaredInstanceInitialValues(const ProjectDocument& manifest, SubsystemInstance& instance) {
    const auto& entry = manifest.file_sources->instances.at(instance.name);
    internal::ApplyManifestInitialValues(instance.model, entry.initial_values, instance.name,
                                        "$.model.subsystems.initial_values");
}

std::vector<SubsystemContactDefaults> AppendSubsystemFromFile(
    VehicleProject& project, std::string name, ProjectFileReference definition,
    const fs::path& data_root, bool read_contact_defaults, const std::string& owner,
    const fs::path& examples_root) {
    auto& instances = owner.empty() ? project.subsystems
                                    : SubsystemInstanceAt(project.subsystems, owner).model.subsystems;
    return DocumentReader(data_root, examples_root)
        .Append(instances, std::move(name), owner, std::move(definition), read_contact_defaults);
}

namespace {
bool StartupBindingMatches(const SubsystemDefinition& model, const ProjectFileSources& sources) {
    const auto& mechanical = model.vehicle_definition;
    const auto same_carrier_binding = [&](const auto& binding) {
        if (!model.wheel_rail_contact_declaration)
            return false;
        const auto& carriers = model.wheel_rail_contact_declaration->carriers;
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

// Keep an existing assignment in its original row, including split vector assignments.
void SetManifestValue(Json& rows, const std::string& target, const std::string& field,
                      const std::string& axis, const Json& value) {
    Json* row = nullptr;
    for (auto& candidate : rows) {
        if (candidate.at("target") != target)
            continue;
        if (!row)
            row = &candidate;
        if (candidate.contains(field) && (axis.empty() || candidate.at(field).contains(axis))) {
            row = &candidate;
            break;
        }
    }
    if (!row) {
        rows.push_back({{"target", target}});
        row = &rows.back();
    }
    auto& property = (*row)[field];
    if (axis.empty())
        property = value;
    else
        property[axis] = value;
}

// Express initial-state edits in the source manifest's vocabulary. Other edits
// leave a difference in the model and the caller embeds that instance instead.
void UpdateManifestValues(Json& original, const Json& edited, const std::string& scope,
                          Json& values) {
    if (original == edited)
        return;
    auto& old_state = original.at("initial_state");
    const auto& state = edited.at("initial_state");
    if (!old_state.is_null() && !state.is_null()) {
        VisitInitialRecordKinds([&]<class Kind>(Kind) {
            const auto key = Kind::kInitialRecordsKey;
            const auto& new_rows = state.at(key);
            auto& rows = old_state.at(key);
            if (rows.size() != new_rows.size())
                return;
            const auto fields = internal::InitialFields(std::type_identity<typename Kind::InitialRecord>{});
            const auto name = std::get<0>(fields).key;
            for (std::size_t i = 0; i < rows.size(); ++i) {
                auto& old_row = rows.at(i);
                const auto& row = new_rows.at(i);
                if (old_row == row || old_row.at(name) != row.at(name))
                    continue;
                const auto target = SubsystemObjectAddress(scope, row.at(name).template get<std::string>());
                // A list left out of the row is empty, whatever the definition states.
                for (const auto& [field, previous] : old_row.items())
                    if (!row.contains(field))
                        SetManifestValue(values[key], target, field, {}, Json::array());
                for (const auto& [field, current] : row.items()) {
                    const auto previous = old_row.value(field, Json());
                    if (current == previous)
                        continue;
                    if (current.is_object() && !current.contains("w")) {
                        for (const auto& [axis, number] : current.items())
                            if (number != previous.at(axis))
                                SetManifestValue(values[key], target, field, axis, number);
                    } else {
                        SetManifestValue(values[key], target, field, {}, current);
                    }
                }
                old_row = row;
            }
        });
    }
    auto& children = original.at("subsystems");
    const auto& edited_children = edited.at("subsystems");
    if (children.size() == edited_children.size()) {
        for (std::size_t i = 0; i < children.size(); ++i) {
            if (children[i].at("name") == edited_children[i].at("name"))
                UpdateManifestValues(children[i].at("model"), edited_children[i].at("model"),
                                     SubsystemObjectAddress(scope, children[i].at("name")), values);
        }
    }
}

void RestoreManifestReferences(Json& model, const ProjectFileSources& sources,
                               const fs::path& path) {
    for (auto& instance : model.at("subsystems")) {
        const auto& name = instance.at("name").get_ref<const std::string&>();
        const auto found = sources.instances.find(name);
        if (found == sources.instances.end())
            continue;
        const auto& source = found->second;
        auto original = source.model_at_open;
        auto values = source.initial_values;
        const auto& edited = instance.at("model");
        UpdateManifestValues(original, edited, {}, values);
        if (original == edited)
            instance = {{"name", name}, {"definition", WriteReference(source.reference, path)},
                        {"initial_values", std::move(values)}};
    }
}

void WriteDocument(const ProjectDocument& document, const fs::path& path, bool saving_definition) {
    auto value = EncodeDocument(document);
    if (const auto& sources = document.file_sources) {
        if (saving_definition)
            RestoreManifestReferences(value.at("model"), *sources, path);
        const bool startup_usable = StartupBindingMatches(document.model, *sources);
        const auto target_directory = fs::absolute(path).parent_path();
        const bool relocate_manifest =
            sources->manifest && target_directory != sources->manifest->project_directory;
        for (const auto& source : sources->resources) {
            // Keep shared track inputs. A runnable project carries its own vehicle and run settings.
            if (!saving_definition && source.field.parent_pointer() != Json::json_pointer("/run/track"))
                continue;
            if (!source.has_local_value && ResourceMatches(value, source, startup_usable)) {
                WriteResourceReference(value, source, WriteReference(source.reference, path));
            } else if (saving_definition && !document.run && !source.import.empty()) {
                // Keep the typed source for wheel parameters and the rail datum when the
                // local contact declaration or initial state has been edited.
                auto& field = value.at(source.field);
                Json local = std::move(field);
                field = {{source.import, WriteReference(source.reference, path)}, {"value", std::move(local)}};
            }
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
    if (model.wheel_rail_contact_declaration && document.run && document.run->wheel_rail_contact) {
        auto& contact = *document.run->wheel_rail_contact;
        project.contact_record = ProjectContactRecord{
            {std::move(*model.wheel_rail_contact_declaration), std::move(contact.wheel),
             std::move(contact.computation)},
            std::move(contact.rail_profile_vertical_datum)};
    } else if (model.wheel_rail_contact_declaration) {
        project.unpaired_contact = std::move(*model.wheel_rail_contact_declaration);
    } else if (document.run && document.run->wheel_rail_contact) {
        project.unpaired_contact = std::move(*document.run->wheel_rail_contact);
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
        model.wheel_rail_contact_declaration = *declaration;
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
    WriteVehicleProjectFile(project, VehicleProjectFilePath(location));
}

void WriteVehicleProjectFile(const VehicleProject& project, const fs::path& path) {
    if (!project.gravitational_acceleration_meters_per_second_squared)
        throw std::invalid_argument(
            "$.run.gravitational_acceleration_meters_per_second_squared cannot be written: the "
            "project states no gravitational acceleration");
    WriteDocument({ProjectModel(project),
                   ProjectRun(project, *project.gravitational_acceleration_meters_per_second_squared),
                   project.file_sources}, path, false);
}

void WriteFrozenVehicleProjectFile(const VehicleProject& project,
                                   const VehicleProjectFileLocation& location) {
    const auto file = fs::absolute(VehicleProjectFilePath(location));
    const auto run = ProjectRun(project, project.gravitational_acceleration_meters_per_second_squared.value());
    configuration::strict_json::WriteJsonFile(file, EncodeDocument({ProjectModel(project), run, {}}), 2);
}

}  // namespace orvd::vehicle_project
