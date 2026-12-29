#include <Eigen/Core>
#include <cmath>
#include <cstdio>
#include <exception>
#include <utility>

#include "orvd/vehicle_project_editing/vehicle_project_editing_session.h"
#include "orvd/vehicle_project_editing/vehicle_project_mechanical_check_report.h"
#include "orvd/vehicle_project_editing/vehicle_project_model_tree_by_domains.h"
#include "orvd/vehicle_project_editing/vehicle_project_preview.h"
#include "orvd/vehicle_project_editing/vehicle_project_property_subjects.h"
#include "orvd/vehicle_project_editing/vehicle_project_subject_properties.h"

// Through the installed editing library, edit a body's initial position, check
// the drawing, and undo the edit. Read the body from the model tree and set
// the project's gravity.

int main(int argc, char** argv) {
    if (argc != 2)
        return 2;
    using namespace orvd;
    try {
        configuration::VehicleDefinition vehicle;
        vehicle.vehicle_name = "smoke_vehicle";
        vehicle.mechanical_definition_identifier = "smoke_vehicle_mechanics";
        vehicle.rigid_bodies.push_back(
            {.name = "carbody",
             .moves_freely_in_world = true,
             .mass_kilograms = 1.0,
             .inertia_moments_about_center_of_mass_kilogram_square_meters =
                 Eigen::Vector3d::Ones()});
        vehicle_project::VehicleProject project{
            .vehicle_definition = std::move(vehicle),
            .gravitational_acceleration_meters_per_second_squared = 9.81,
            .initial_state = {.free_bodies = {{.body_name = "carbody"}}},
            .simulation = {
                1'000'000, 100'000, 50'000'000, 1,
                {orvd::configuration::ZhaiIntegrationParameters{10'000}, 100}}};

        vehicle_project_editing::VehicleProjectEditingSession session(std::move(project), argv[1]);
        const vehicle_project::ElementReference carbody{vehicle_project::ElementKind::kRigidBody,
                                                        "carbody"};
        const bool edited = session
                                .SetSubjectProperty(carbody, "initial_state.position_meters",
                                                    Eigen::Vector3d(0, 0, -1))
                                .has_value();
        const bool unsaved_after_edit = session.has_unsaved_changes();
        const vehicle_project_editing::MechanicalCheckReport report = session.CheckMechanics();
        const auto& preview = session.preview();
        const bool drawn_at_edited_position =
            preview.has_value() && preview->rigid_bodies.size() == 1 &&
            std::abs(preview->rigid_bodies[0].origin_in_drawing_frame_meters.z() + 1.0) <= 1.0e-12;
        session.Undo();
        const auto readings =
            vehicle_project_editing::ReadSubjectProperties(session.project(), carbody);
        const bool undone =
            session.revision() == 2 && session.can_redo() && !session.has_unsaved_changes() &&
            session.project().initial_state.free_bodies[0].position_meters.z() == 0.0;
        const auto tree = vehicle_project_editing::DescribeModelTree(session.project());
        const bool body_in_tree =
            tree.size() > 1 && tree[1].children.size() == 1 &&
            tree[1].children[0].subject == vehicle_project_editing::PropertySubject{carbody};
        const bool gravity_set =
            session
                .SetSubjectProperty(vehicle_project_editing::ProjectSettings::kGravity,
                                    "gravitational_acceleration_meters_per_second_squared", 9.8)
                .has_value() &&
            session.project().gravitational_acceleration_meters_per_second_squared == 9.8;
        if (!edited || !unsaved_after_edit || !report.refusals.empty() ||
            !drawn_at_edited_position || !undone || readings.empty() || !body_in_tree ||
            !gravity_set) {
            std::fprintf(stderr,
                         "installed vehicle project editing did not edit, check, draw and undo the "
                         "project it was given, describe its tree or set its gravity\n");
            return 1;
        }
        std::puts("installed vehicle project editing smoke passed");
        return 0;
    } catch (const std::exception& error) {
        std::fprintf(stderr, "installed vehicle project editing smoke failed: %s\n", error.what());
        return 1;
    }
}
