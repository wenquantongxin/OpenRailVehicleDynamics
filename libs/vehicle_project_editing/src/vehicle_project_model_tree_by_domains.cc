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
    [[nodiscard]] bool AtRoot() const { return path_.empty(); }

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

ModelTreeNode DescribeGlobals() {
    return {
        .key = "globals",
        .title = Title{.en = "Globals", .zh = "全局"},
        .children = {
            SettingsRow(ProjectSettings::kGravity, {.en = "Gravity", .zh = "重力加速度"}),
            SettingsRow(ProjectSettings::kVehicleIdentity,
                        {.en = "Model identity", .zh = "模型标识"},
                        Title{.en = "Save as gives the model both names.",
                              .zh = "另存为时设定这两个名称。"}),
            SettingsRow(ProjectSettings::kInitialConditions,
                        {.en = "Initial conditions", .zh = "初始条件"}),
            NotProvidedRow(
                "views", {.en = "Views", .zh = "观察视角"},
                {.en = "Saved viewpoints of the 3D view.", .zh = "三维视图的保存视角。"}),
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
ModelTreeNode DescribeBodies(const auto& project, ElementRowKeys& keys) {
    ModelTreeNode bodies{.key = keys.DomainKey("bodies"), .title = Title{.en = "Bodies", .zh = "刚体"}};
    if (keys.AtRoot())
        bodies.creates.push_back({.kind = ElementKind::kRigidBody});
    const auto& frames = project.vehicle_definition.fixed_frames;
    std::vector<bool> listed(frames.size(), false);
    auto parts_by_body = GeometryByBody(project);
    for (const configuration::VehicleRigidBodyDefinition& body :
         project.vehicle_definition.rigid_bodies) {
        ModelTreeNode body_row = ElementRow(keys, {ElementKind::kRigidBody, body.name});
        // An unattached or conflicting body's row says what is the matter.
        if constexpr (std::same_as<std::remove_cvref_t<decltype(project)>, VehicleProject>) {
            const RigidBodyAttachment attachment = ReadRigidBodyAttachment(project, body.name);
            if (attachment.state == RigidBodyAttachmentState::kUnattached ||
                attachment.state == RigidBodyAttachmentState::kConflicting)
                body_row.note = attachment.note;
        }
        ModelTreeNode markers{.key = "markers:" + body_row.key,
                              .title = Title{.en = "Markers", .zh = "标记点"}};
        if (keys.AtRoot())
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
        if (keys.AtRoot()) {
            for (const ElementKind kind :
                 {ElementKind::kVisualBox, ElementKind::kVisualCylinder, ElementKind::kVisualSphere})
                geometry.creates.push_back(
                    {.kind = kind,
                     .fixed_properties = {{"body_name", ReferencedElementName{body.name}}}});
        }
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
            owner_not_found.children.push_back(
                ElementRow(keys, {ElementKind::kFixedFrame, frames[index].name}));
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

// The joints. The row's "+" creates no joint on its own: it attaches one of the
// bodies hanging on no joint that can take one, the free bodies that can and
// the unattached ones.
ModelTreeNode DescribeJoints(const VehicleProject& project, ElementRowKeys& keys) {
    ModelTreeNode joints = DescribeElementList(project, keys, "joints",
                                               {.en = "Joints", .zh = "铰"}, internal::kJointKinds);
    for (const configuration::VehicleRigidBodyDefinition& body :
         project.vehicle_definition.rigid_bodies) {
        const RigidBodyAttachment attachment = ReadRigidBodyAttachment(project, body.name);
        if ((attachment.state == RigidBodyAttachmentState::kFree && attachment.can_take_joint) ||
            attachment.state == RigidBodyAttachmentState::kUnattached) {
            joints.attaches.push_back({ElementKind::kRigidBody, body.name});
        }
    }
    return joints;
}

// The force elements, each kind of which the row creates.
ModelTreeNode DescribeForceElements(const auto& project, ElementRowKeys& keys) {
    ModelTreeNode force_elements =
        DescribeElementList(project, keys, "force_elements", {.en = "Force elements", .zh = "力元"},
                            internal::kForceElementKinds);
    if (keys.AtRoot())
        for (const ElementKind kind : internal::kForceElementKinds)
            force_elements.creates.push_back({.kind = kind});
    return force_elements;
}

// The contact carriers, each with the interfaces naming it, then the
// interfaces whose carrier the project does not have. An interface is listed
// under the first carrier of its carrier's name.
ModelTreeNode DescribeContactCarriers(const configuration::VehicleContactDeclaration& declaration,
                                      ElementRowKeys& keys) {
    ModelTreeNode carriers{
        .key = keys.DomainKey("contact_carriers"),
        .title = Title{.en = "Contact carriers", .zh = "接触承载体"},
        .note = Title{.en = "The bodies carrying the wheel-rail contacts: rigid wheelsets, or axle "
                            "bridges whose wheels turn independently.",
                      .zh = "承担轮轨接触的刚体：刚性轮对，或车轮独立旋转的轴桥。"}};
    if (keys.AtRoot())
        carriers.creates.push_back({.kind = ElementKind::kContactCarrier});
    const auto& interfaces = declaration.interfaces;
    std::vector<bool> listed(interfaces.size(), false);
    for (const configuration::VehicleContactCarrierDeclaration& carrier : declaration.carriers) {
        ModelTreeNode carrier_row =
            ElementRow(keys, {ElementKind::kContactCarrier, carrier.carrier_name});
        if (keys.AtRoot())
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

ModelTreeNode DescribeSubsystems(const std::vector<vehicle_project::SubsystemInstance>& instances,
                                 const ElementRowKeys& parent) {
    ModelTreeNode subsystems{.key = parent.DomainKey("subsystems"),
                             .title = Title{"Subsystems", "子系统"},
                             .adds_subsystem = parent.AtRoot()};
    for (const auto& instance : instances) {
        const auto path = parent.Address(instance.name);
        ElementRowKeys keys(path);
        ModelTreeNode row{.key = keys.DomainKey("instance"), .subject = InstanceSubject{path}};
        const auto& model = *instance.model;
        row.children.push_back(DescribeBodies(model, keys));
        row.children.push_back(DescribeElementList(model, keys, "joints", {"Joints", "铰"},
                                                   internal::kJointKinds));
        row.children.push_back(DescribeForceElements(model, keys));
        if (model.contact_declaration) {
            ModelTreeNode contact{.key = keys.DomainKey("wheel_rail"),
                                  .title = Title{"Wheel-rail", "轮轨"}};
            contact.children.push_back(DescribeContactCarriers(*model.contact_declaration, keys));
            row.children.push_back(std::move(contact));
        }
        if (!model.subsystems.empty())
            row.children.push_back(DescribeSubsystems(model.subsystems, keys));
        subsystems.children.push_back(std::move(row));
    }
    return subsystems;
}

}  // namespace

std::vector<ModelTreeNode> DescribeModelTree(
    const VehicleProject& project, const std::vector<ModelTreeChoiceOption>& track_geometries,
    const std::vector<ModelTreeChoiceOption>& cross_sections,
    const std::vector<ModelTreeChoiceOption>& irregularities, bool definition) {
    ElementRowKeys keys;
    std::vector<ModelTreeNode> domains;
    if (!definition)
        domains.push_back(DescribeGlobals());
    domains.push_back(DescribeBodies(project, keys));
    domains.push_back(DescribeJoints(project, keys));
    domains.push_back(DescribeForceElements(project, keys));
    if (definition) {
        if (RootContactDeclaration(project))
            domains.push_back(DescribeWheelRail(project, keys, false));
        domains.push_back(DescribeSubsystems(project.subsystems, keys));
        return domains;
    }
    domains.push_back(NotProvidedRow(
        "constraints", {.en = "Constraints", .zh = "约束"},
        {.en = "Constraints that close kinematic loops.", .zh = "闭合运动链的约束。"}));
    domains.push_back(DescribeWheelRail(project, keys, true));
    ModelTreeNode track{.key = "track", .title = Title{"Track", "线路"}};
    if (project.track) {
        track.children.push_back(
            SettingsRow(ProjectSettings::kTrackGeometry, {"Line parameters", "线形参数"}));
        internal::AppendTrackProfiles(project.track->geometry, track.children);
        auto section =
            SettingsRow(ProjectSettings::kTrackCrossSection, {"Track cross section", "铺轨横断面"});
        const auto action = [](ModelTreeChoiceAction replace) {
            return ModelTreeNode{.key = replace.command,
                                 .title = replace.title,
                                 .choice_action = std::move(replace)};
        };
        section.children.push_back(action({"replace_track_cross_section",
                                           "track_cross_section_path",
                                           {"Replace cross section", "替换横断面"},
                                           cross_sections}));
        track.children.push_back(std::move(section));
        auto source =
            SettingsRow(ProjectSettings::kIrregularity, {"Track irregularity", "轨道不平顺"});
        auto options = irregularities;
        options.insert(options.begin(), {"None · 无", std::string(kNoIrregularityChoice)});
        source.children.push_back(action({"select_track_irregularity",
                                          "library_identifier",
                                          {"Select dataset", "选用数据"},
                                          std::move(options)}));
        source.children.push_back(action(internal::SelectSpectrumAction()));
        if (const auto* spectrum =
                std::get_if<vehicle_project::ProjectSpectrum>(&project.track->irregularity)) {
            auto parameters = SettingsRow(ProjectSettings::kSpectrumParameters,
                                          {"Spectrum parameters", "谱参数"});
            internal::AppendSpectrumTables(*spectrum, parameters.children);
            source.children.push_back(std::move(parameters));
        }
        auto form = [&](std::string command, Title title, std::vector<CommandFormField> fields) {
            source.children.push_back(
                {.key = command,
                 .title = std::move(title),
                 .form_action = ModelTreeFormAction{std::move(command), std::move(fields)}});
        };
        form("import_irregularity_manifest", {"Import manifest and series", "导入清单和序列"},
             {{kManifestUpload, {"Manifest", "清单"}, "file", true, ".json"},
              {kSeriesUploads,
               {"Referenced series files", "清单引用的序列文件"},
               "files",
               true,
               ".json"}});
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
        form("import_irregularity_columns", {"Import CSV or TSV", "导入 CSV 或 TSV"},
             std::move(columns));
        for (const auto& channel : configuration::kIrregularityChannels) {
            const auto page = internal::ChannelPage(channel.component);
            source.children.push_back(SettingsRow(
                page.settings, {std::string(page.title.en), std::string(page.title.zh)}));
        }
        track.children.push_back(std::move(source));
        track.children.push_back(action({"replace_track_geometry",
                                         "track_geometry_path",
                                         {"Replace line geometry", "替换线形"},
                                         track_geometries}));
    } else {
        track.note = kNotConfigured;
    }
    domains.push_back(std::move(track));
    domains.push_back(DescribeSubsystems(project.subsystems, keys));
    return domains;
}

Title ElementKindTitle(ElementKind kind) {
    switch (kind) {
        case ElementKind::kRigidBody:
            return {.en = "Rigid body", .zh = "刚体"};
        case ElementKind::kFixedFrame:
            return {.en = "Marker", .zh = "标记点"};
        case ElementKind::kRevoluteJoint:
            return {.en = "Revolute joint", .zh = "转动铰"};
        case ElementKind::kBallRpyJoint:
            return {.en = "Ball joint", .zh = "球铰"};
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
        case ElementKind::kContactInterface:
            return {.en = "Wheel-rail contact", .zh = "轮轨接触"};
    }
    throw std::invalid_argument("vehicle project element kind " +
                                std::to_string(std::to_underlying(kind)) +
                                " is none of the element kinds");
}

}  // namespace orvd::vehicle_project_editing
