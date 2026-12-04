#pragma once

#include <array>
#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>
#include <string_view>

#include "qualification_run_summary.h"
#include "orvd/configuration/simulation_settings.h"

#include "orvd/configuration/mechanical_assembly_input.h"
#include "orvd/configuration/resolved_startup_state.h"

namespace orvd::dynamics_qualification::internal {

inline constexpr std::size_t kRepresentativeBodyCount = 3;

enum class QualificationVehicle { kGz18, kIrw };

[[nodiscard]] configuration::MechanicalAssemblyInput ResolveQualificationAssemblyInput(
    QualificationVehicle vehicle, const std::filesystem::path& vehicle_definition_path,
    const configuration::ResolvedStartupState& startup,
    const std::filesystem::path& track_geometry_path, const std::filesystem::path& data_root,
    const std::optional<std::string>& irregularity_identifier,
    const std::optional<std::filesystem::path>& consist_path);

enum class TrackIrregularityRequirement {
    kForbidden,
    kRequired,
};

struct QualificationRunConfiguration final {
    std::filesystem::path vehicle_definition_path;
    std::filesystem::path resolved_startup_state_path;
    std::filesystem::path track_geometry_path;
    std::filesystem::path orvd_data_root;
    std::optional<std::string> track_irregularity_identifier;
    std::filesystem::path output_directory;
    std::int64_t duration_nanoseconds{};
    std::int64_t sample_period_nanoseconds{};
    // Publishes `<output>/scene_record/` from the same dense samples and
    // observation context the qualification observations use. It adds no
    // integrator stop and leaves every existing artefact unchanged.
    bool publish_scene_record{false};
    std::optional<std::filesystem::path> integration_config_path;
    std::optional<std::filesystem::path> consist_path;
};

// A closed, private recipe used only by the two migration executables. It is
// deliberately not a public arbitrary-vehicle simulation interface.
struct VehicleQualificationRecipe final {
    std::string_view vehicle_label;
    QualificationVehicle vehicle;
    std::array<std::string_view, kRepresentativeBodyCount>
        representative_body_names;
    double relative_tolerance{};
    double generalized_position_absolute_tolerance{};
    double generalized_velocity_absolute_tolerance{};
    double series_force_absolute_tolerance_newtons{};
    configuration::OdeIntegrationMethod default_integration_recipe;
    int expected_generalized_position_count{};
    int expected_generalized_velocity_count{};
    int expected_series_force_state_count{};
    int expected_vehicle_wrench_count{};
    TrackIrregularityRequirement track_irregularity_requirement{};
};

[[nodiscard]] QualificationRunSummary RunVehicleQualification(
    const QualificationRunConfiguration& configuration,
    const VehicleQualificationRecipe& recipe);

}  // namespace orvd::dynamics_qualification::internal
