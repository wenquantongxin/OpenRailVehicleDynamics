#include "project_scene_assets.h"

#include <Eigen/Geometry>
#include <algorithm>
#include <map>
#include <nlohmann/json.hpp>
#include <utility>

#include "orvd/configuration/mechanical_assembly_input.h"

namespace orvd::simulate_project {
namespace {

scene_record::SceneTrackFrame RecordFrame(const Eigen::Vector3d& origin,
                                         const Eigen::Matrix3d& rotation) {
    const Eigen::Quaterniond orientation(rotation);
    return {{origin.x(), origin.y(), origin.z()},
            {orientation.w(), orientation.x(), orientation.y(), orientation.z()}};
}

double SquaredDistanceToSegment(const Eigen::Vector3d& point, const Eigen::Vector3d& from,
                                const Eigen::Vector3d& to) {
    const Eigen::Vector3d chord = to - from;
    const double fraction = std::clamp((point - from).dot(chord) / chord.squaredNorm(), 0.0, 1.0);
    return (point - from - fraction * chord).squaredNorm();
}

// Parts belong to instances. A wheel section belongs to its definition, which several
// instances can share. Interface names link the recorded placements to that section.
struct InstanceVisuals {
    using Json = nlohmann::json;
    Json parts = Json::array();
    Json wheel_sections = Json::array();
    std::map<const vehicle_project::VisualDefinition*, std::size_t> section_indices;

    void Append(const vehicle_project::SubsystemDefinition& definition, const std::string& path) {
        const auto qualified = [&](const std::string& local) {
            return configuration::SolverObjectName(vehicle_project::SubsystemObjectAddress(path, local));
        };
        if (const auto& visual = definition.visual_definition) {
            auto layer = Json::parse(vehicle_project::SerializeVisualDefinition(*visual));
            for (auto& part : layer.at("parts")) {
                for (const auto* key : {"name", "body_name"})
                    part[key] = qualified(part.at(key).get_ref<const std::string&>());
                parts.push_back(std::move(part));
            }
            if (visual->wheel_section && definition.contact_declaration) {
                const auto [position, first] = section_indices.emplace(&*visual, wheel_sections.size());
                if (first)
                    wheel_sections.push_back({{"section", std::move(layer.at("wheel_visual"))},
                                              {"interfaces", Json::array()}});
                auto& interfaces = wheel_sections[position->second].at("interfaces");
                for (const auto& wheel : definition.contact_declaration->interfaces)
                    interfaces.push_back(qualified(wheel.interface_name));
            }
        }
        for (const auto& child : definition.subsystems)
            Append(*child.model, vehicle_project::SubsystemObjectAddress(path, child.name));
    }
};

}  // namespace

scene_record::SceneAssets MakeProjectSceneAssets(const vehicle_project::VehicleProject& project) {
    scene_record::SceneAssets assets;
    if (project.subsystems.empty()) {
        if (project.visual_definition)
            assets.visual_definition_json =
                vehicle_project::SerializeVisualDefinition(*project.visual_definition);
    } else {
        InstanceVisuals visuals;
        visuals.Append(vehicle_project::ProjectModel(project), {});
        assets.visual_definition_json = nlohmann::json{
            {"length_unit", "meter"}, {"parts", std::move(visuals.parts)},
            {"wheel_sections", std::move(visuals.wheel_sections)}}.dump();
    }
    return assets;
}

ProjectSceneTrack::ProjectSceneTrack(const vehicle_project_editing::VehicleProjectPreview& preview)
    : preview_(preview), extension_lengths_(preview.path_extension_lengths_meters) {}

void ProjectSceneTrack::IncludeBodyOrigins(
    const multibody_model::MultibodyModel& model,
    const multibody_model::MultibodyEvaluationContext& context,
    std::span<const multibody_model::RigidBodyHandle> track_bodies) {
    const auto& path = preview_.path_frames;
    if (path.empty())
        return;
    const std::array ends{&path.front(), &path.back()};
    for (const auto body : track_bodies) {
        const Eigen::Vector3d point = model.CalcPoseInWorld(context, body).translation();
        std::array<double, 2> lengths, distances;
        for (std::size_t i = 0; i < ends.size(); ++i) {
            const Eigen::Vector3d direction =
                (i == 0 ? -1.0 : 1.0) * ends[i]->rotation_inertial_from_track().col(0);
            const Eigen::Vector3d offset = point - ends[i]->origin_in_inertial_meters();
            lengths[i] = std::max(0.0, offset.dot(direction));
            distances[i] = (offset - lengths[i] * direction).squaredNorm();
        }
        const std::size_t end = distances[0] < distances[1] ? 0 : 1;
        if (lengths[end] <= extension_lengths_[end])
            continue;
        // A body on a curve can be ahead of an end plane while still over the
        // defined line. Extend the tangent only when it is the closest path.
        const auto closer_segment = [&](const auto& a, const auto& b) {
            return SquaredDistanceToSegment(point, a.origin_in_inertial_meters(),
                                            b.origin_in_inertial_meters()) < distances[end];
        };
        if (std::adjacent_find(path.begin(), path.end(), closer_segment) == path.end())
            extension_lengths_[end] = lengths[end];
    }
}

void ProjectSceneTrack::WriteTo(scene_record::SceneRecordWriter& writer) const {
    const auto& path = preview_.path_frames;
    if (path.empty())
        return;
    scene_record::SceneTrackDrawing drawing{{}, extension_lengths_, preview_.swept_sections, {}};
    for (const auto& pose : path)
        drawing.path_frames.push_back(RecordFrame(pose.origin_in_inertial_meters(),
                                                  pose.rotation_inertial_from_track()));
    for (std::size_t section = 0; section < preview_.section_frames.size(); ++section) {
        auto& frames = drawing.section_frames.emplace_back();
        const auto& ends = preview_.nominal_section_ends[section];
        const auto append_extension = [&](std::size_t end) {
            if (extension_lengths_[end] <= preview_.path_extension_lengths_meters[end])
                return;
            const auto& pose = ends[end];
            const auto& boundary = end == 0 ? path.front() : path.back();
            const Eigen::Vector3d tangent =
                (end == 0 ? -1.0 : 1.0) * boundary.rotation_inertial_from_track().col(0);
            const auto append = [&](double length) {
                frames.push_back(RecordFrame(pose.origin + length * tangent, pose.rotation));
            };
            if (end == 0)
                append(extension_lengths_[end]);
            // Preserve a step in irregularity at the boundary: only the
            // design interval carries excitation.
            if (preview_.path_extension_lengths_meters[end] == 0.0)
                append(0.0);
            if (end == 1)
                append(extension_lengths_[end]);
        };
        append_extension(0);
        for (const auto& pose : preview_.section_frames[section])
            frames.push_back(RecordFrame(pose.origin, pose.rotation));
        append_extension(1);
    }
    writer.WriteTrackDrawing(std::move(drawing));
}

}  // namespace orvd::simulate_project
