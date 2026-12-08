#include <cstdio>
#include <exception>
#include <stdexcept>
#include <string>
#include <vector>

#include "orvd/configuration/assemble_mechanical_system.h"
#include "orvd/configuration/load_vehicle_contact_record.h"
#include "orvd/configuration/load_vtt_straight_line_controller.h"
#include "orvd/configuration/vtt_straight_line_event_session.h"
#include "orvd/vehicle_project/generate_assembly_inputs_from_vehicle_project.h"
#include "orvd/vehicle_project/make_vehicle_project_from_vehicle_definition.h"
#include "orvd/vehicle_project/resolve_project_assembly_input.h"
#include "orvd/vehicle_project/vehicle_project.h"
#include "orvd/vehicle_project/vehicle_project_file_reading_and_writing.h"
#include "orvd/vehicle_project/vehicle_project_files_in_directory.h"
#include "orvd/vehicle_project/vehicle_project_invariants.h"

// The installed vehicle project used through its public headers and archive
// alone: a project is built around a one-body definition, its body placed at a
// start-up pose and grouped, the project checked and the definition generated
// back, and the project saved into a directory of projects, listed there and
// read back.

int main(int argc, char** argv) {
    using namespace orvd;
    if (argc != 3) {
        std::fprintf(stderr, "usage: vehicle_project_installation_smoke PROJECT_DIRECTORY DATA_ROOT\n");
        return 2;
    }
    try {
        configuration::VehicleDefinition vehicle;
        vehicle.vehicle_name = "smoke_vehicle";
        vehicle.mechanical_definition_identifier = "smoke_vehicle_mechanics";
        vehicle.rigid_bodies.push_back(
            {.name = "carbody", .moves_freely_in_world = true, .mass_kilograms = 1.0});
        auto project = vehicle_project::MakeVehicleProject(
            vehicle,
            {1'000'000, 100'000, 50'000'000,
             {orvd::configuration::ZhaiIntegrationParameters{10'000}, 100}});
        project.initial_state.free_bodies.front().position_meters.z() = -1.0;
        project.element_groups.push_back(
            {.name = "car", .members = {{vehicle_project::ElementKind::kRigidBody, "carbody"}}});
        vehicle_project::RequireVehicleProjectInvariants(project);
        const auto generated = vehicle_project::GenerateVehicleDefinition(project);
        bool contact_record_refused = false;
        try {
            (void)vehicle_project::GenerateVehicleContactRecord(project);
        } catch (const std::invalid_argument&) {
            contact_record_refused = true;
        }

        project.gravitational_acceleration_meters_per_second_squared = 9.81;
        project.visual_definition.emplace();
        const std::filesystem::path data_root = argv[2];
        const auto contact = configuration::LoadVehicleContactRecordFromJsonFile(
            data_root / "vehicle_library/gz18/contact_record.json", data_root);
        project.unpaired_contact = vehicle_project::ProjectContactSettings{
            contact.wheel, contact.computation, {"uic60_rail_profile", 0.0}};
        vehicle_project::AppendSubsystemFromFile(project, "car",
            {true, "vehicle_library/gz18/subsystem.json"}, data_root);
        const vehicle_project::VehicleProjectFileLocation file{argv[1], "smoke_vehicle"};
        vehicle_project::WriteVehicleProjectFile(project, file);
        const vehicle_project::VehicleProject read = vehicle_project::ReadVehicleProjectFile(file);
        const bool saved_and_read_back =
            vehicle_project::ListVehicleProjectNames(file.directory) ==
                std::vector<std::string>{file.name} &&
            read.vehicle_definition.rigid_bodies.size() == 1 &&
            read.subsystems.at(0).name == "car" &&
            read.subsystems.at(0).model.vehicle_definition.rigid_bodies.size() ==
                project.subsystems[0].model.vehicle_definition.rigid_bodies.size() &&
            read.initial_state.free_bodies.size() == 1 &&
            read.initial_state.free_bodies[0].position_meters.z() == -1.0 &&
            read.element_groups.size() == 1 &&
            read.gravitational_acceleration_meters_per_second_squared == 9.81 &&
            read.visual_definition.has_value() &&
            vehicle_project::RootWheelSettings(read)->profile == contact.wheel.profile;

        if (project.initial_state.free_bodies[0].position_meters.z() != -1.0 ||
            generated.rigid_bodies.size() != 1 || generated.rigid_bodies[0].name != "carbody" ||
            !contact_record_refused || !saved_and_read_back) {
            std::fprintf(stderr,
                         "installed vehicle project did not place, check, generate and save the "
                         "vehicle it imported\n");
            return 1;
        }
        const auto vtt = vehicle_project::ReadProjectDocument(
            data_root / "vehicle_library/vtt/subsystem.json", data_root);
        const auto assembled = configuration::AssembleMechanicalSystem(
            vehicle_project::ResolveProjectAssemblyInput(vtt.model, 9.81, {}, {}));
        const auto& model = assembled.vehicle_system->model();
        const auto* torque = assembled.vehicle_system->active_torque_plan();
        if (model.num_rigid_bodies() != 27 || model.angle_parameter_names().size() != 6 ||
            !torque || torque->channel_count() != 12 || model.num_generalized_positions() != 37 ||
            model.num_generalized_velocities() != 36 ||
            assembled.vehicle_system->system().internal_state_range().size() != 12) {
            std::fputs("installed VTT body, input or state counts differ\n", stderr);
            return 1;
        }
        const auto controller = configuration::LoadVttStraightLineControllerFromJsonFile(
            data_root / "controller_library/vtt/straight_line_controller.json");
        const configuration::VttStraightLineEventSession session(
            *assembled.vehicle_system, controller.binding, control::VttStraightLineController(controller.gains));
        std::puts("installed vehicle project smoke passed");
        return 0;
    } catch (const std::exception& error) {
        std::fprintf(stderr, "installed vehicle project smoke failed: %s\n", error.what());
        return 1;
    }
}
