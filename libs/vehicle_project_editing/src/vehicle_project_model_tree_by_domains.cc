#include "orvd/vehicle_project_editing/vehicle_project_model_tree_by_domains.h"

#include <algorithm>
#include <cstddef>
#include <map>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "orvd/vehicle_project/vehicle_project_element_kind_records.h"
#include "orvd/vehicle_project_editing/vehicle_project_rigid_body_attachments.h"
#include "simulation_settings_editing.h"
#include "vehicle_project_element_name_spaces.h"
#include "vehicle_project_irregularity_channels.h"
#include "vehicle_project_spectrum_editing.h"
#include "vehicle_project_track_profile_operations.h"

namespace orvd::vehicle_project_editing {
namespace {

using vehicle_project::ElementKind;
using vehicle_project::ElementReference;
using vehicle_project::SubsystemObjectAddress;
using vehicle_project::VehicleProject;

// Row keys. A row of its own, a domain or settings, has a word without ':'
// for its key. An element row's key is its kind's word, followed for a
// record repeating a kind and name already listed by '#' and the record's
// count among them, then ':' and the element's name; a row below an element
// row has what it is, ':' and the element row's key. What lies before the
// first ':' says which row it is and what follows whose, so no two rows share
// a key, while a project file holding two records of one kind under one name
// still has a row for each.
class ElementRowKeys {
  public:
    explicit ElementRowKeys(std::string path = {}) : path_(std::move(path)) {}

    [[nodiscard]] std::string DomainKey(std::string key) const {
        return path_.empty() ? key : key + ":" + path_;
    }
    [[nodiscard]] std::string Address(const std::string& name) const {
        return SubsystemObjectAddress(path_, name);
    }

    std::string KeyOf(const ElementReference& element) {
        const std::size_t count = ++listed_[{element.kind, element.name}];
        std::string key(vehicle_project::ElementKindWord(element.kind));
        if (count > 1) {
            key += "#" + std::to_string(count);
        }
        return key + ":" + element.name;
    }

  private:
    std::string path_;
    std::map<std::pair<ElementKind, std::string>, std::size_t> listed_;
};

ModelTreeNode ElementRow(ElementRowKeys& keys, ElementReference element) {
    element.name = keys.Address(element.name);
    return {.key = keys.KeyOf(element), .subject = std::move(element)};
}

ModelTreeNode SettingsRow(ProjectSettings settings, Title title,
                          std::optional<Title> note = std::nullopt) {
    return {.key = std::string(ProjectSettingsWord(settings)),
            .title = std::move(title),
            .subject = settings,
            .note = std::move(note)};
}

ModelTreeNode NotProvidedRow(std::string key, Title title, Title note) {
    return {.key = std::move(key),
            .title = std::move(title),
            .provided = false,
            .note = std::move(note)};
}

bool DeclaresWheelRailContact(const VehicleProject& project) {
    const auto has_interfaces = [](const configuration::VehicleContactDeclaration& contact) {
        return !contact.interfaces.empty();
    };
    const auto* root = RootContactDeclaration(project);
    bool declared = root && has_interfaces(*root);
    VisitSubsystemInstances(project, [&](const auto& instance, const std::string&) {
        const auto& contact = instance.model.wheel_rail_contact_declaration;
        declared = declared || (contact && has_interfaces(*contact));
    });
    return declared;
}

// The elements whose nominal force a preload calculation keeps, with the components it keeps
// if a force has several.
std::vector<std::string> KeptPreloads(const VehicleProject& project) {
    std::vector<std::string> kept;
    const auto list = [&](const auto& state, const std::string& path) {
        for (const auto& force : state.translational_spring_dampers) {
            std::string axes;
            for (std::size_t axis = 0; axis < force.components_kept_by_preload.size(); ++axis)
                if (force.components_kept_by_preload[axis])
                    axes += std::string(axes.empty() ? "" : ", ") + "XYZ"[axis];
            if (!axes.empty())
                kept.push_back(SubsystemObjectAddress(path, force.element_name) + " (" + axes + ")");
        }
        for (const auto& force : state.point_to_point_hysteretic_springs)
            if (force.kept_by_preload)
                kept.push_back(SubsystemObjectAddress(path, force.element_name));
    };
    list(project.initial_state, {});
    VisitSubsystemInstances(project, [&](const auto& instance, const std::string& path) {
        if (instance.model.initial_state) list(*instance.model.initial_state, path);
    });
    return kept;
}

bool DeclaresConstraints(const VehicleProject& project) {
    bool declared = project.vehicle_definition.HasConstraints();
    VisitSubsystemInstances(project, [&](const auto& instance, const std::string&) {
        declared = declared || instance.model.vehicle_definition.HasConstraints();
    });
    return declared;
}

// Closing the start on the constraints, with the free bodies and joints that a start is stated
// for to choose from.
ModelTreeFormAction CloseStartAction(const VehicleProject& project) {
    std::vector<ModelTreeChoiceOption> bodies, joints;
    const auto list = [&](const auto& state, const std::string& path) {
        const auto add = [&](auto& options, const std::string& name) {
            const auto address = SubsystemObjectAddress(path, name);
            options.push_back({address, address});
        };
        for (const auto& body : state.free_bodies) add(bodies, body.body_name);
        for (const auto& joint : state.revolute_joints) add(joints, joint.joint_name);
        for (const auto& joint : state.ball_rpy_joints) add(joints, joint.joint_name);
        for (const auto& joint : state.prismatic_joints) add(joints, joint.joint_name);
    };
    list(project.initial_state, {});
    VisitSubsystemInstances(project, [&](const auto& instance, const std::string& path) {
        if (instance.model.initial_state) list(*instance.model.initial_state, path);
    });
    return {.command = "close_start_on_constraints",
            .title = {"Re-close on the constraints", "重新闭合"},
            .fields = {{"held_joints",
                        {"Joints kept as stated", "保持不动的铰"},
                        "choices",
                        false,
                        {},
                        std::move(joints)},
                       {"held_free_bodies",
                        {"Free bodies kept as stated", "保持不动的自由体"},
                        "choices",
                        false,
                        {},
                        std::move(bodies)}},
            .note = Title{"Moves the stated initial positions and velocities to where the "
                          "constraints are met. What is ticked stays as stated, but for rounding, "
                          "and all others follow, each change taking the least kinetic energy. "
                          "Dimensions, masses and force elements stay. If several positions close, "
                          "the one found may not be the one meant. The preview lists only entries "
                          "with a noticeable change in position (Δq) or velocity (Δv).",
                          "从所填的初始位置和速度出发，移到满足约束处。勾选的保持所填（舍入量级的"
                          "修正除外），其余跟随，改动按动能最小分配。尺寸、质量和力元不变。机构有"
                          "多种闭合方式时，求得的未必符合预期。预览只列出位置 (Δq) 或速度 (Δv) "
                          "有明显改动的项。"},
            .previews = true};
}

ModelTreeNode DescribeInitialConditions(const VehicleProject& project) {
    auto row = SettingsRow(ProjectSettings::kInitialConditions,
                           {.en = "Initial conditions", .zh = "初始条件"});
    const bool has_tyres = internal::ProjectIntegrationStates(project).tyre_lateral_force;
    const bool has_constraints = DeclaresConstraints(project);
    if (!has_tyres)
        row.actions.emplace_back(ModelTreeFormAction{
            .command = "solve_preload",
            .title = {"Calculate preloads (pose unchanged)", "计算预载荷（位姿不变）"},
            .note = Title{
                "Recalculates target wheel loads and preloads of springs that have stiffness "
                "and are not set to be kept. The calculation closes any constraints within "
                "rounding and includes the other force elements at rest. The recorded pose "
                "and initial velocities stay unchanged.",
                "重算有刚度且未设为保持的弹簧预载荷和目标轮载。有约束时，先在舍入范围内闭合"
                "位姿。其余力元按静止条件参与计算，工程中记录的位姿和初速不变。"},
            .keeps = KeptPreloads(project)});
    if (has_tyres || DeclaresWheelRailContact(project))
        row.actions.emplace_back(ModelTreeFormAction{
            .command = "solve_running_start",
            .title = {"Calculate starting state (spring preloads unchanged)",
                      "求起动状态（弹簧预载荷不变）"},
            .fields = {{"speed_meters_per_second", {"Speed (m/s)", "车速 (m/s)"}, "number", true}},
            .note =
                has_tyres
                    ? Title{"Finds the pose, the velocities, the initial internal forces of force "
                            "elements and the lateral tyre forces for running freely at the stated "
                            "speed.",
                            "按所填车速求自由行驶时的位姿、速度、力元的初始内力和轮胎横向力。"}
                    : Title{"Calculates initial body velocities, wheel speeds and internal forces "
                            "at the specified speed. The pose and target wheel loads remain "
                            "unchanged.",
                            "按所填车速求各部件的初始速度、车轮转速和力元内力。位姿和目标轮载不变。"}});
    if (has_constraints) row.actions.emplace_back(CloseStartAction(project));
    return row;
}

ModelTreeNode DescribeGlobals(const VehicleProject& project) {
    return {
        .key = "globals",
        .title = Title{.en = "Globals", .zh = "全局"},
        .children = {
            NotProvidedRow(
                "views", {.en = "Views", .zh = "观察视角"},
                {.en = "Saved viewpoints of the 3D view.", .zh = "三维视图的保存视角。"}),
            SettingsRow(ProjectSettings::kGravity, {.en = "Gravity", .zh = "重力加速度"}),
            SettingsRow(ProjectSettings::kVehicleIdentity,
                        {.en = "Model identity", .zh = "模型标识"},
                        Title{.en = "Save as gives the model both names.",
                              .zh = "另存为时设定这两个名称。"}),
            DescribeInitialConditions(project),
            SettingsRow(ProjectSettings::kSimulationSettings, {"Simulation settings", "仿真设置"}),
        }};
}

std::map<std::string, std::vector<ElementReference>> GeometryByBody(const auto& project) {
    std::map<std::string, std::vector<ElementReference>> by_body;
    if (project.visual_definition) {
        VisitVisualPartsInOrder(*project.visual_definition, [&](const auto& part) {
            by_body[part.body_name].push_back({VisualPartKind(part), part.name});
        });
    }
    return by_body;
}

// Every rigid body with its markers and geometry, then the markers whose body
// the project does not have. A marker is listed under the first body of its
// body's name.
ModelTreeNode DescribeBodies(const VehicleProject& root, const auto& project, ElementRowKeys& keys,
                             ModelTreeNode& joints, ModelTreeNode& world_markers) {
    ModelTreeNode bodies{.key = keys.DomainKey("bodies"), .title = Title{.en = "Bodies", .zh = "刚体"}};
    bodies.creates.push_back({.kind = ElementKind::kRigidBody});
    const auto& frames = project.vehicle_definition.fixed_frames;
    std::vector<bool> listed(frames.size(), false);
    auto parts_by_body = GeometryByBody(project);
    for (const configuration::VehicleRigidBodyDefinition& body :
         project.vehicle_definition.rigid_bodies) {
        ModelTreeNode body_row = ElementRow(keys, {ElementKind::kRigidBody, body.name});
        const ElementReference element{ElementKind::kRigidBody, keys.Address(body.name)};
        const auto attachment = ReadRigidBodyAttachment(root, element.name);
        if (attachment.state == RigidBodyAttachmentState::kUnattached ||
            attachment.state == RigidBodyAttachmentState::kConflicting)
            body_row.note = attachment.note;
        if (attachment.can_take_joint && attachment.state != RigidBodyAttachmentState::kHangsOnJoint)
            joints.attaches.push_back(element);
        ModelTreeNode markers{.key = "markers:" + body_row.key,
                              .title = Title{.en = "Markers", .zh = "标记点"}};
        markers.creates.push_back(
            {.kind = ElementKind::kFixedFrame,
             .fixed_properties = {{"body_name", ReferencedElementName{body.name}}}});
        for (std::size_t index = 0; index < frames.size(); ++index) {
            if (!listed[index] && frames[index].body_name == body.name) {
                markers.children.push_back(
                    ElementRow(keys, {ElementKind::kFixedFrame, frames[index].name}));
                listed[index] = true;
            }
        }
        body_row.children.push_back(std::move(markers));
        ModelTreeNode geometry{.key = "geometry:" + body_row.key,
                               .title = Title{.en = "Geometry", .zh = "几何"}};
        for (const ElementKind kind :
             {ElementKind::kVisualBox, ElementKind::kVisualCylinder, ElementKind::kVisualSphere})
            geometry.creates.push_back(
                {.kind = kind,
                 .fixed_properties = {{"body_name", ReferencedElementName{body.name}}}});
        if (const auto found = parts_by_body.find(body.name); found != parts_by_body.end()) {
            for (const ElementReference& part : found->second) {
                geometry.children.push_back(ElementRow(keys, part));
            }
            parts_by_body.erase(found);
        }
        body_row.children.push_back(std::move(geometry));
        bodies.children.push_back(std::move(body_row));
    }
    ModelTreeNode owner_not_found{
        .key = keys.DomainKey("markers_owner_not_found"),
        .title = Title{.en = "Owner not found", .zh = "归属未解析"},
        .note = Title{.en = "Markers and shapes naming a body this project does not have.",
                      .zh = "所指刚体不在本工程中的标记点和外形。"}};
    for (std::size_t index = 0; index < frames.size(); ++index) {
        if (!listed[index]) {
            auto& owner = configuration::IsWorldFrameName(frames[index].body_name)
                              ? world_markers : owner_not_found;
            owner.children.push_back(ElementRow(keys, {ElementKind::kFixedFrame, frames[index].name}));
        }
    }
    for (const auto& [owner, parts] : parts_by_body) {
        for (const ElementReference& part : parts) {
            owner_not_found.children.push_back(ElementRow(keys, part));
        }
    }
    if (!owner_not_found.children.empty()) {
        bodies.children.push_back(std::move(owner_not_found));
    }
    return bodies;
}

// One list of the elements of `kinds`, in outline order, creating any of them.
ModelTreeNode DescribeElementList(const auto& project, ElementRowKeys& keys,
                                  std::string key, Title title,
                                  std::span<const ElementKind> kinds) {
    ModelTreeNode list{.key = keys.DomainKey(std::move(key)), .title = std::move(title)};
    for (const ElementKind kind : kinds) {
        vehicle_project::VisitElementKind(kind, [&]<typename Kind>(Kind) {
            for (const auto& record : *Kind::Records(project))
                list.children.push_back(ElementRow(keys, {kind, record.*Kind::kElementName}));
        });
    }
    return list;
}

// The joints row attaches a body through the same choice as its property panel.
void AppendMechanicalRows(std::vector<ModelTreeNode>& rows, const VehicleProject& root,
                          const auto& model, ElementRowKeys& keys) {
    auto joints = DescribeElementList(model, keys, "joints", {"Joints", "铰"}, internal::kJointKinds);
    ModelTreeNode markers{.key = keys.DomainKey("world_markers"),
                          .title = Title{"World markers", "世界标记点"}};
    markers.creates.push_back({.kind = ElementKind::kFixedFrame,
        .fixed_properties = {{"body_name", ReferencedElementName{configuration::kWorldFrameName}}}});
    if constexpr (std::same_as<std::remove_cvref_t<decltype(model)>, VehicleProject>) {
        auto origin = ElementRow(keys, {ElementKind::kFixedFrame, configuration::kWorldFrameName});
        origin.title = kWorldOriginTitle;
        markers.children.push_back(std::move(origin));
    }
    rows.push_back(DescribeBodies(root, model, keys, joints, markers));
    rows.push_back(std::move(markers));
    constexpr std::array frames{ElementKind::kAngleDrivenFrame};
    auto angle_frames = DescribeElementList(model, keys, "angle_driven_frames", {"Angle-driven frames", "输入转角坐标系"}, frames);
    angle_frames.creates.push_back({.kind = ElementKind::kAngleDrivenFrame});
    rows.push_back(std::move(angle_frames));
    rows.push_back(std::move(joints));
    auto forces = DescribeElementList(model, keys, "force_elements", {"Force elements", "力元"},
                                      internal::kForceElementKinds);
    for (const ElementKind kind : internal::kForceElementKinds)
        forces.creates.push_back({.kind = kind});
    forces.creates.push_back({.kind = ElementKind::kActiveTorqueCouple});
    for (const auto& couple : model.vehicle_definition.active_torque_couples)
        forces.children.push_back(ElementRow(keys, {ElementKind::kActiveTorqueCouple, couple.channel_name}));
    rows.push_back(std::move(forces));
    ModelTreeNode constraints{.key = keys.DomainKey("constraints"),
                              .title = Title{"Constraints", "约束"}};
    VisitConstraintsInOrder(model.vehicle_definition, [&](const auto& record) {
        constraints.children.push_back(
            ElementRow(keys, {vehicle_project::ConstraintKind(record), record.name}));
    });
    for (const auto kind : internal::kConstraintKinds)
        constraints.creates.push_back({.kind = kind});
    rows.push_back(std::move(constraints));
}

void AppendTyreRoadRow(std::vector<ModelTreeNode>& rows, const auto& model, ElementRowKeys& keys,
                      const std::vector<ModelTreeChoiceOption>& tyre_properties) {
    constexpr std::array tyres{ElementKind::kTyreRoadContact};
    auto contacts = DescribeElementList(model, keys, "tyre_road", {"Tyre-road", "轮胎与路面"}, tyres);
    contacts.creates.push_back({.kind = ElementKind::kTyreRoadContact});
    for (auto& tyre : contacts.children)
        tyre.actions.emplace_back(ModelTreeChoiceAction{"replace_tyre_parameters", "parameters_path",
            {"Load tyre parameters", "载入轮胎参数"}, tyre_properties});
    rows.push_back(std::move(contacts));
}

// The contact carriers, each with the interfaces naming it, then the
// interfaces whose carrier the project does not have. An interface is listed
// under the first carrier of its carrier's name.
ModelTreeNode DescribeContactCarriers(const configuration::VehicleContactDeclaration& declaration,
                                      ElementRowKeys& keys) {
    ModelTreeNode carriers{
        .key = keys.DomainKey("contact_carriers"),
        .title = Title{.en = "Contact carriers", .zh = "接触承载体"},
        .note = Title{.en = "Each carrier supplies the track station and non-spinning profile axes "
                            "for its wheel-rail contacts.",
                      .zh = "承载体为其轮轨接触提供线路里程和不随车轮自旋的型面坐标轴。"}};
    carriers.creates.push_back({.kind = ElementKind::kContactCarrier});
    const auto& interfaces = declaration.interfaces;
    std::vector<bool> listed(interfaces.size(), false);
    for (const configuration::VehicleContactCarrierDeclaration& carrier : declaration.carriers) {
        ModelTreeNode carrier_row =
            ElementRow(keys, {ElementKind::kContactCarrier, carrier.carrier_name});
        carrier_row.creates.push_back(
            {.kind = ElementKind::kContactInterface,
             .fixed_properties = {{"carrier_name", ReferencedElementName{carrier.carrier_name}}}});
        for (std::size_t index = 0; index < interfaces.size(); ++index) {
            if (!listed[index] && interfaces[index].carrier_name == carrier.carrier_name) {
                carrier_row.children.push_back(ElementRow(
                    keys, {ElementKind::kContactInterface, interfaces[index].interface_name}));
                listed[index] = true;
            }
        }
        carriers.children.push_back(std::move(carrier_row));
    }
    ModelTreeNode owner_not_found{
        .key = keys.DomainKey("contact_interfaces_owner_not_found"),
        .title = Title{.en = "Owner not found", .zh = "归属未解析"},
        .note = Title{.en = "Wheel-rail contacts naming a carrier this project does not have.",
                      .zh = "所指承载体不在本工程中的轮轨接触。"}};
    for (std::size_t index = 0; index < interfaces.size(); ++index) {
        if (!listed[index]) {
            owner_not_found.children.push_back(ElementRow(
                keys, {ElementKind::kContactInterface, interfaces[index].interface_name}));
        }
    }
    if (!owner_not_found.children.empty()) {
        carriers.children.push_back(std::move(owner_not_found));
    }
    return carriers;
}

const Title kNotConfigured{"Not configured", "未配置"};

ModelTreeNode DescribeWheelRail(const VehicleProject& project, ElementRowKeys& keys,
                               bool include_run_settings) {
    ModelTreeNode wheel_rail{.key = "wheel_rail", .title = Title{"Wheel-rail", "轮轨"}};
    if (include_run_settings && vehicle_project::RootWheelSettings(project)) {
        wheel_rail.children.push_back(SettingsRow(ProjectSettings::kWheel, {"Wheel", "车轮"}));
        wheel_rail.children.push_back(SettingsRow(ProjectSettings::kContactComputation,
                                                  {"Contact computation", "接触计算"}));
    }
    if (const auto* declaration = RootContactDeclaration(project))
        wheel_rail.children.push_back(DescribeContactCarriers(*declaration, keys));
    if (wheel_rail.children.empty())
        wheel_rail.note = kNotConfigured;
    return wheel_rail;
}

ModelTreeNode DescribeSubsystems(const VehicleProject& root,
                                 const std::vector<vehicle_project::SubsystemInstance>& instances,
                                 const ElementRowKeys& parent,
                                 const std::vector<ModelTreeChoiceOption>& tyre_properties) {
    ModelTreeNode subsystems{.key = parent.DomainKey("subsystems"),
                             .title = Title{"Subsystems", "子系统"},
                             .adds_subsystem = true};
    for (const auto& instance : instances) {
        const auto path = parent.Address(instance.name);
        ElementRowKeys keys(path);
        ModelTreeNode row{.key = keys.DomainKey("instance"), .subject = InstanceSubject{path}};
        const auto& model = instance.model;
        AppendMechanicalRows(row.children, root, model, keys);
        AppendTyreRoadRow(row.children, model, keys, tyre_properties);
        if (model.wheel_rail_contact_declaration) {
            ModelTreeNode contact{.key = keys.DomainKey("wheel_rail"),
                                  .title = Title{"Wheel-rail", "轮轨"}};
            contact.children.push_back(DescribeContactCarriers(*model.wheel_rail_contact_declaration, keys));
            row.children.push_back(std::move(contact));
        }
        row.children.push_back(DescribeSubsystems(root, model.subsystems, keys, tyre_properties));
        subsystems.children.push_back(std::move(row));
    }
    return subsystems;
}

}  // namespace

std::vector<ModelTreeNode> DescribeModelTree(
    const VehicleProject& project, const std::vector<ModelTreeChoiceOption>& track_geometries,
    const std::vector<ModelTreeChoiceOption>& cross_sections,
    const std::vector<ModelTreeChoiceOption>& irregularities, bool definition,
    const std::vector<ModelTreeChoiceOption>& tyre_properties) {
    ElementRowKeys keys;
    std::vector<ModelTreeNode> domains;
    if (!definition)
        domains.push_back(DescribeGlobals(project));
    AppendMechanicalRows(domains, project, project, keys);
    AppendTyreRoadRow(domains, project, keys, tyre_properties);
    if (definition) {
        if (RootContactDeclaration(project))
            domains.push_back(DescribeWheelRail(project, keys, false));
        domains.push_back(DescribeSubsystems(project, project.subsystems, keys, tyre_properties));
        return domains;
    }
    domains.push_back(DescribeWheelRail(project, keys, true));
    ModelTreeNode track{.key = "track", .title = Title{"Track", "线路"}};
    if (project.track) {
        auto line = SettingsRow(ProjectSettings::kTrackGeometry, {"Line geometry", "线形"});
        line.actions.emplace_back(ModelTreeChoiceAction{
            "replace_track_geometry", "track_geometry_path",
            {"Replace line geometry", "替换线形"}, track_geometries});
        internal::AppendTrackProfiles(project.track->geometry, line.children);
        track.children.push_back(std::move(line));
        auto section =
            SettingsRow(ProjectSettings::kTrackCrossSection, {"Track cross section", "铺轨横断面"});
        section.actions.emplace_back(ModelTreeChoiceAction{
            "replace_track_cross_section", "track_cross_section_path",
            {"Replace cross section", "替换横断面"}, cross_sections});
        track.children.push_back(std::move(section));
        auto source =
            SettingsRow(ProjectSettings::kIrregularity, {"Track irregularity", "轨道不平顺"});
        auto options = irregularities;
        options.insert(options.begin(), {"None · 无", std::string(kNoIrregularityChoice)});
        source.actions.emplace_back(ModelTreeChoiceAction{
            "select_track_irregularity", "library_identifier",
            {"Select dataset or set to none", "选用数据或设为无"}, std::move(options)});
        source.actions.emplace_back(internal::SelectSpectrumAction());
        if (const auto* spectrum =
                std::get_if<vehicle_project::ProjectSpectrum>(&project.track->irregularity)) {
            auto parameters = SettingsRow(ProjectSettings::kSpectrumParameters,
                                          {"Spectrum parameters", "谱参数"});
            internal::AppendSpectrumTables(*spectrum, parameters.children);
            source.children.push_back(std::move(parameters));
        }
        source.actions.emplace_back(ModelTreeFormAction{
            "import_irregularity_manifest", {"Import manifest and series", "导入清单和序列"},
            {{kManifestUpload, {"Manifest", "清单"}, "file", true, ".json"},
             {kSeriesUploads, {"Referenced series files", "清单引用的序列文件"},
              "files", true, ".json"}}});
        std::vector<CommandFormField> columns{
            {kDatasetIdentifier, {"Dataset identifier", "数据标识"}, "text", true}};
        for (const auto& channel : configuration::kIrregularityChannels) {
            const IrregularityColumnFields names{std::string(channel.name)};
            const auto title = internal::ChannelPage(channel.component).title;
            const std::string en(title.en), zh(title.zh);
            columns.push_back(
                {names.file, {en + " file", zh + "文件"}, "file", channel.required, ".csv,.tsv"});
            columns.push_back({names.station,
                               {en + " station column (m)", zh + "里程列 (m)"},
                               "text",
                               channel.required});
            columns.push_back({names.value,
                               {en + " value column (" + std::string(channel.unit) + ")",
                                zh + "数值列 (" + std::string(channel.unit) + ")"},
                               "text",
                               channel.required});
        }
        source.actions.emplace_back(ModelTreeFormAction{
            "import_irregularity_columns", {"Import CSV or TSV", "导入 CSV 或 TSV"},
            std::move(columns)});
        for (const auto& channel : configuration::kIrregularityChannels) {
            const auto page = internal::ChannelPage(channel.component);
            source.children.push_back(SettingsRow(
                page.settings, {std::string(page.title.en), std::string(page.title.zh)}));
        }
        track.children.push_back(std::move(source));
    } else {
        track.note = kNotConfigured;
    }
    domains.push_back(std::move(track));
    domains.push_back(DescribeSubsystems(project, project.subsystems, keys, tyre_properties));
    return domains;
}

Title ElementKindTitle(ElementKind kind) {
    switch (kind) {
        case ElementKind::kRigidBody:
            return {.en = "Rigid body", .zh = "刚体"};
        case ElementKind::kFixedFrame:
            return {.en = "Marker", .zh = "标记点"};
        case ElementKind::kAngleDrivenFrame:
            return {.en = "Angle-driven frame", .zh = "输入转角坐标系"};
        case ElementKind::kRevoluteJoint:
            return {.en = "Revolute joint", .zh = "转动铰"};
        case ElementKind::kBallRpyJoint:
            return {.en = "Ball joint", .zh = "球铰"};
        case ElementKind::kPrismaticJoint:
            return {.en = "Prismatic joint", .zh = "移动副"};
        case ElementKind::kWeldJoint:
            return {.en = "Weld joint", .zh = "固结铰"};
        case ElementKind::kTranslationalSpringDamper:
            return {.en = "Translational spring-damper", .zh = "平动弹簧阻尼"};
        case ElementKind::kRollSpringDamperCouple:
            return {.en = "Roll spring-damper couple", .zh = "侧滚弹簧阻尼力偶"};
        case ElementKind::kSeriesSpringViscousDamper:
            return {.en = "Series spring and viscous damper", .zh = "串联弹簧粘滞阻尼"};
        case ElementKind::kPointToPointSeriesSpringBilinearDamper:
            return {.en = "Point-to-point series spring and bilinear damper",
                    .zh = "点对点串联弹簧双线性阻尼"};
        case ElementKind::kSaturatedPiecewiseLinearDamper:
            return {.en = "Saturated piecewise-linear damper", .zh = "饱和分段线性阻尼"};
        case ElementKind::kReferenceFrameLinearBushing:
            return {.en = "Linear bushing in the reference frame", .zh = "参考坐标系线性衬套"};
        case ElementKind::kPointToPointLinearSpringDamper:
            return {.en = "Point-to-point linear spring-damper", .zh = "点对点线性弹簧阻尼"};
        case ElementKind::kPointToPointHystereticSpring:
            return {.en = "Point-to-point hysteretic spring", .zh = "点对点迟滞弹簧"};
        case ElementKind::kPointPlaneContact:
            return {.en = "Point-plane contact", .zh = "点—平面接触"};
        case ElementKind::kRevoluteSpringDamper:
            return {.en = "Revolute spring-damper", .zh = "转动铰弹簧阻尼"};
        case ElementKind::kPrescribedForce:
            return {.en = "Prescribed force", .zh = "定向力"};
        case ElementKind::kFramePairConstraint:
            return {.en = "Frame pair constraint", .zh = "坐标系对约束"};
        case ElementKind::kCoordinateCouplingConstraint:
            return {.en = "Coordinate coupling", .zh = "坐标耦合"};
        case ElementKind::kDistanceConstraint:
            return {.en = "Distance constraint", .zh = "定距约束"};
        case ElementKind::kVisualBox:
            return {.en = "Box", .zh = "长方体"};
        case ElementKind::kVisualCylinder:
            return {.en = "Cylinder", .zh = "圆柱"};
        case ElementKind::kVisualSphere:
            return {.en = "Sphere", .zh = "球"};
        case ElementKind::kVisualAxes:
            return {.en = "Axes", .zh = "坐标轴"};
        case ElementKind::kContactCarrier:
            return {.en = "Contact carrier", .zh = "接触承载体"};
        case ElementKind::kActiveTorqueCouple:
            return {.en = "Active torque couple", .zh = "主动转矩力偶"};
        case ElementKind::kTyreRoadContact:
            return {.en = "Tyre-road contact", .zh = "轮胎与路面接触"};
        case ElementKind::kContactInterface:
            return {.en = "Wheel-rail contact", .zh = "轮轨接触"};
    }
    throw std::invalid_argument("vehicle project element kind " +
                                std::to_string(std::to_underlying(kind)) +
                                " is none of the element kinds");
}

}  // namespace orvd::vehicle_project_editing
