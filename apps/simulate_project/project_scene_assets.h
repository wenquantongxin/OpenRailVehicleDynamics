#pragma once

#include <array>
#include <span>

#include "orvd/multibody_model/multibody_model.h"
#include "orvd/scene_record/scene_record_writer.h"
#include "orvd/vehicle_project_editing/vehicle_project_preview.h"

namespace orvd::simulate_project {

[[nodiscard]] scene_record::SceneAssets MakeProjectSceneAssets(
    const vehicle_project::VehicleProject& project);

// Retains the checked sweep and extends its boundary tangents only as far as
// the sampled body origins travel. The preview must outlive the recording.
class ProjectSceneTrack {
   public:
    explicit ProjectSceneTrack(const vehicle_project_editing::VehicleProjectPreview& preview);
    void IncludeBodyOrigins(const multibody_model::MultibodyModel& model,
                            const multibody_model::MultibodyEvaluationContext& context,
                            std::span<const multibody_model::RigidBodyHandle> track_bodies);
    void WriteTo(scene_record::SceneRecordWriter& writer) const;

   private:
    const vehicle_project_editing::VehicleProjectPreview& preview_;
    std::array<double, 2> extension_lengths_;
};

}  // namespace orvd::simulate_project
