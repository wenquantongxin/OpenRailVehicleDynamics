#include <Eigen/Geometry>
#include <algorithm>
#include <cstdio>
#include <exception>
#include <limits>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "orvd/configuration/load_resolved_startup_state.h"
#include "orvd/configuration/load_track_geometry.h"
#include "orvd/configuration/load_vehicle_contact_record.h"
#include "orvd/configuration/load_vehicle_definition.h"
#include "orvd/configuration/vehicle_contact_record.h"
#include "orvd/configuration/vehicle_contact_topology.h"
#include "orvd/vehicle_project/generate_assembly_inputs_from_vehicle_project.h"
#include "orvd/vehicle_project/make_vehicle_project_from_vehicle_definition.h"
#include "orvd/vehicle_project/vehicle_project.h"
#include "orvd/vehicle_project/vehicle_project_element_kind_records.h"
#include "orvd/vehicle_project/vehicle_project_initial_state.h"
#include "orvd/vehicle_project/vehicle_project_invariants.h"
#include "simulation_settings_example.h"
#include "vehicle_project_comparison.h"

// Both bundled vehicles generate their original mechanical records. Free bodies
// start at the origin and contact carriers supply the wheel-pair stations.
// Exercise group edits, invalid initial coordinates and start-up bindings.

namespace {

using namespace orvd;
using configuration_record_comparison::Same;
using vehicle_project::ElementGroup;
using vehicle_project::ElementKind;
using vehicle_project::VehicleProject;

[[noreturn]] void Fail(const std::string& detail) {
    throw std::runtime_error(detail);
}

void Require(bool condition, const std::string& detail) {
    if (!condition) {
        Fail(detail);
    }
}

// `action` must throw std::invalid_argument with a message containing
// `offender`.
template <typename Action>
void RequireRefusal(Action action, const std::string& offender, const std::string& what) {
    try {
        action();
    } catch (const std::invalid_argument& error) {
        Require(std::string_view(error.what()).find(offender) != std::string_view::npos,
                what + " was refused without naming " + offender + ": " + error.what());
        return;
    }
    Fail(what + " was accepted");
}

struct ReferenceVehicle {
    configuration::VehicleDefinition definition;
    configuration::ResolvedStartupState startup_state;
    configuration::VehicleContactRecord contact_record;
};

void VerifyImportAndGeneration(const ReferenceVehicle& reference) {
    const std::string& vehicle_name = reference.definition.vehicle_name;
    const VehicleProject project = vehicle_project::MakeVehicleProject(
        reference.definition, orvd::testing::kSimulationSettingsExample);
    Require(!project.contact_record &&
                !project.gravitational_acceleration_meters_per_second_squared &&
                project.element_groups.empty() && !project.visual_definition,
            vehicle_name + ": an imported project holds more than its vehicle definition");
    vehicle_project::RequireVehicleProjectInvariants(project);
    RequireRefusal([&] { (void)vehicle_project::GenerateResolvedStartupState(project); },
                   "requires the track reference frame",
                   "generating a start-up record from world coordinates");
    Require(Same(reference.definition, vehicle_project::GenerateVehicleDefinition(project)),
            vehicle_name +
                ": the definition generated from the imported project differs from "
                "the loaded one");

    for (const auto& pose : project.initial_state.free_bodies) {
        Require(
            pose.position_meters.isZero(0) && pose.rotation_reference_from_body.coeffs() ==
                                                  Eigen::Quaterniond::Identity().coeffs(),
            vehicle_name + ": initial pose of '" + pose.body_name + "' differs from the origin");
    }

    RequireRefusal([&project] { (void)vehicle_project::GenerateVehicleContactRecord(project); },
                   "wheel-rail contact record",
                   vehicle_name + ": generating the contact record of a project without one");
}

void VerifyContactCarriersProvideStations(const ReferenceVehicle& reference) {
    const std::string& vehicle_name = reference.definition.vehicle_name;
    VehicleProject project{.vehicle_definition = reference.definition,
                           .simulation = orvd::testing::kSimulationSettingsExample};
    project.contact_record.emplace(reference.contact_record);
    // With the imported list emptied, the stations can only come from the
    // carriers.
    project.vehicle_definition.mechanical_track_station_layout
        .wheel_pair_station_reference_body_names.clear();
    const configuration::VehicleDefinition generated =
        vehicle_project::GenerateVehicleDefinition(project);
    Require(generated.mechanical_track_station_layout.wheel_pair_station_reference_body_names ==
                reference.definition.mechanical_track_station_layout
                    .wheel_pair_station_reference_body_names,
            vehicle_name +
                ": the wheel-pair stations generated from the contact carriers differ "
                "from the list the vehicle file states");
    Require(Same(reference.definition, generated),
            vehicle_name +
                ": generating with a contact record changed more than the wheel-pair "
                "stations");
    Require(Same(reference.contact_record, vehicle_project::GenerateVehicleContactRecord(project)),
            vehicle_name + ": the generated contact record differs from the project's");
}

void VerifyInitialRecordRefusals(const VehicleProject& placed) {
    const std::string& vehicle_name = placed.vehicle_definition.vehicle_name;
    VehicleProject project = placed;
    const auto check_project = [&project] {
        vehicle_project::RequireVehicleProjectInvariants(project);
    };

    vehicle_project::VisitInitialRecordKinds([&]<typename Kind>(Kind) {
        auto& coordinates = project.initial_state.*Kind::kInitialRecords;
        const auto name_member = Kind::kInitialName;
        if (!coordinates.empty()) {
            const auto last = coordinates.back();
            coordinates.pop_back();
            RequireRefusal(check_project, "omits '" + last.*name_member + "'",
                           vehicle_name + ": missing initial record");
            coordinates.push_back(last);
            coordinates.push_back(last);
            RequireRefusal(check_project, "repeats '" + last.*name_member + "'",
                           vehicle_name + ": duplicate initial record");
            coordinates.pop_back();
        }
    });

    const auto jointed_body =
        std::ranges::find(placed.vehicle_definition.rigid_bodies, false,
                          &configuration::VehicleRigidBodyDefinition::moves_freely_in_world);
    Require(jointed_body != placed.vehicle_definition.rigid_bodies.end(),
            vehicle_name + " has no body that is not free");
    project.initial_state.free_bodies.push_back({.body_name = jointed_body->name});
    RequireRefusal(check_project, "initial_state.free_bodies['" + jointed_body->name + "']",
                   vehicle_name + ": a pose of a body that does not move freely");

    const vehicle_project::FreeBodyInitialState& first = placed.initial_state.free_bodies.front();
    project = placed;
    project.initial_state.free_bodies.front().position_meters.y() =
        std::numeric_limits<double>::quiet_NaN();
    RequireRefusal(check_project,
                   "initial_state.free_bodies['" + first.body_name + "'].position_meters",
                   vehicle_name + ": a nonfinite initial position");

    project = placed;
    project.initial_state.free_bodies.front().rotation_reference_from_body.coeffs() *= 2.0;
    RequireRefusal(
        check_project,
        "initial_state.free_bodies['" + first.body_name + "'].rotation_reference_from_body",
        vehicle_name + ": a rotation that is not a unit quaternion");
}

// A carrier and its body share a name; as members of different kinds they are
// different elements and may sit in different groups.
std::vector<ElementGroup> MakeElementGroups(const VehicleProject& project) {
    const configuration::VehicleDefinition& vehicle = project.vehicle_definition;
    const configuration::VehicleContactDeclaration& declaration =
        project.contact_record->definition.declaration;
    return {
        {.name = "running gear",
         .members = {{ElementKind::kContactCarrier, declaration.carriers.front().carrier_name}},
         .subgroups = {{.name = "first wheel pair",
                        .members = {{ElementKind::kRigidBody,
                                     declaration.carriers.front().body_name},
                                    {ElementKind::kContactInterface,
                                     declaration.interfaces.front().interface_name}}}}},
        {.name = "suspension",
         .members = {{ElementKind::kTranslationalSpringDamper,
                      vehicle.translational_spring_dampers.front().name},
                     {ElementKind::kRevoluteJoint, vehicle.revolute_joints.front().name}}},
        {.name = "attachments",
         .members = {{ElementKind::kFixedFrame, vehicle.fixed_frames.front().name}}},
    };
}

void VerifyGroupingOnlyOrganises(VehicleProject project) {
    const std::string& vehicle_name = project.vehicle_definition.vehicle_name;
    const configuration::VehicleDefinition definition =
        vehicle_project::GenerateVehicleDefinition(project);
    const configuration::VehicleContactRecord contact_record =
        vehicle_project::GenerateVehicleContactRecord(project);
    const auto require_generation_unchanged = [&](const std::string& step) {
        vehicle_project::RequireVehicleProjectInvariants(project);
        Require(Same(definition, vehicle_project::GenerateVehicleDefinition(project)) &&
                    Same(contact_record, vehicle_project::GenerateVehicleContactRecord(project)),
                vehicle_name + ": " + step + " changed a generated record");
    };

    project.element_groups = MakeElementGroups(project);
    require_generation_unchanged("grouping");

    // "attachments" becomes a subgroup of "suspension".
    project.element_groups[1].subgroups.push_back(std::move(project.element_groups[2]));
    project.element_groups.pop_back();
    require_generation_unchanged("nesting a group");

    // The revolute joint moves from "suspension" into the nested group.
    ElementGroup& suspension = project.element_groups[1];
    suspension.subgroups[0].members.push_back(suspension.members.back());
    suspension.members.pop_back();
    require_generation_unchanged("moving a member");

    project.element_groups[0].name = "bogies";
    require_generation_unchanged("renaming a group");
}

void VerifyGroupRefusals(const VehicleProject& grouped) {
    const std::string& vehicle_name = grouped.vehicle_definition.vehicle_name;
    const configuration::VehicleContactCarrierDeclaration& carrier =
        grouped.contact_record->definition.declaration.carriers.front();
    VehicleProject project = grouped;
    const auto check_project = [&project] {
        vehicle_project::RequireVehicleProjectInvariants(project);
    };

    project.element_groups[1].members.push_back({ElementKind::kRigidBody, "absent_body"});
    RequireRefusal(check_project, "rigid body 'absent_body'",
                   vehicle_name + ": a member naming a missing element");

    project = grouped;
    project.element_groups[1].members.push_back({ElementKind::kFixedFrame, carrier.body_name});
    RequireRefusal(check_project, "fixed frame '" + carrier.body_name + "'",
                   vehicle_name + ": a member naming a body as a fixed frame");

    project = grouped;
    project.contact_record.reset();
    project.initial_state.contact_carriers.clear();
    RequireRefusal(check_project, "contact carrier '" + carrier.carrier_name + "'",
                   vehicle_name + ": a contact carrier as a member of a project without contact");

    project = grouped;
    project.element_groups[1].members.push_back({ElementKind::kRigidBody, carrier.body_name});
    RequireRefusal(check_project,
                   "rigid body '" + carrier.body_name +
                       "', which element_groups['running gear'].subgroups['first wheel pair'] "
                       "already contains",
                   vehicle_name + ": an element in two groups");

    project = grouped;
    project.element_groups[2].members.push_back(grouped.element_groups[2].members.front());
    RequireRefusal(check_project, "which element_groups['attachments'] already contains",
                   vehicle_name + ": an element twice in one group");

    project = grouped;
    project.element_groups[0].subgroups.push_back({.name = "first wheel pair"});
    RequireRefusal(check_project, "repeats the group name 'first wheel pair'",
                   vehicle_name + ": two sibling groups of one name");

    project = grouped;
    project.element_groups.push_back({.name = ""});
    RequireRefusal(check_project, "element_groups[3].name is empty",
                   vehicle_name + ": a group without a name");
}

void VerifyReferenceVehicle(const ReferenceVehicle& reference,
                            const vehicle_project::ProjectTrack& track) {
    VerifyImportAndGeneration(reference);
    VerifyContactCarriersProvideStations(reference);

    VehicleProject project = vehicle_project::MakeVehicleProject(
        reference.definition, orvd::testing::kSimulationSettingsExample, reference.contact_record);
    project.track = track;
    vehicle_project::ImportInitialState(project, reference.startup_state);
    VerifyInitialRecordRefusals(project);

    VerifyGroupingOnlyOrganises(project);
    project.element_groups = MakeElementGroups(project);
    VerifyGroupRefusals(project);
}

void VerifyStartupStateBinding(const ReferenceVehicle& gz18, const ReferenceVehicle& irw,
                               const vehicle_project::ProjectTrack& track) {
    auto project = vehicle_project::MakeVehicleProject(
        irw.definition, orvd::testing::kSimulationSettingsExample, irw.contact_record);
    project.track = track;
    vehicle_project::ImportInitialState(project, irw.startup_state);
    RequireRefusal([&] { vehicle_project::ImportInitialState(project, gz18.startup_state); },
                   "'" + gz18.startup_state.vehicle_binding.vehicle_name + "'",
                   "placing the IRW project at the GZ18 start-up poses");

    auto other_contact = irw.startup_state;
    other_contact.wheel_rail_binding.rail_profile_identifier += "_other";
    vehicle_project::ImportInitialState(project, other_contact);
    Require(project.contact_record->rail_profile_vertical_datum.rail_profile_identifier ==
                other_contact.wheel_rail_binding.rail_profile_identifier,
            "import lost the rail profile of the resolved datum");
    RequireRefusal([&] { (void)vehicle_project::GenerateResolvedStartupState(project); },
                   "rail vertical datum",
                   "generating a start-up state with a mismatched rail datum");

    auto& declaration = project.contact_record->definition.declaration;
    auto& carrier = declaration.carriers.front();
    const std::string old_carrier_name = carrier.carrier_name;
    carrier.carrier_name = "independent_carrier_name";
    for (auto& interface : declaration.interfaces) {
        if (interface.carrier_name == old_carrier_name) {
            interface.carrier_name = carrier.carrier_name;
        }
    }
    vehicle_project::ImportInitialState(project, irw.startup_state);
    Require(std::ranges::find(project.initial_state.contact_carriers, carrier.carrier_name,
                              &vehicle_project::CarrierTargetSupportForces::carrier_name) !=
                    project.initial_state.contact_carriers.end() &&
                vehicle_project::GenerateResolvedStartupState(project) == irw.startup_state,
            "target support forces did not follow the carrier's name and its supporting body");

    // The mechanical definition identifier binds as well as the vehicle name.
    configuration::ResolvedStartupState other_mechanics = irw.startup_state;
    other_mechanics.vehicle_binding.mechanical_definition_identifier = "edited_irw_mechanics";
    RequireRefusal([&] { vehicle_project::ImportInitialState(project, other_mechanics); },
                   "'edited_irw_mechanics'",
                   "placing the IRW project at poses resolved for another mechanical definition");

    // The preload of such a spring would be lost on either way.
    project.vehicle_definition.point_to_point_hysteretic_springs.emplace_back().name = "coupler";
    project.initial_state.point_to_point_hysteretic_springs.push_back({"coupler", 250.0, true});
    const auto with_coupler = project.initial_state;
    RequireRefusal([&] { vehicle_project::ImportInitialState(project, irw.startup_state); },
                   "hysteretic spring 'coupler'", "importing a start-up state without its preload");
    Require(project.initial_state == with_coupler, "a refused import changed the initial state");
    RequireRefusal([&] { (void)vehicle_project::GenerateResolvedStartupState(project); },
                   "hysteretic spring 'coupler'", "generating a start-up state without its preload");
}

}  // namespace

int main(int argc, char** argv) {
    if (argc != 9) {
        std::fprintf(stderr,
                     "usage: verify_vehicle_project GZ18_VEHICLE GZ18_STARTUP_STATE GZ18_CONTACT "
                     "IRW_VEHICLE IRW_STARTUP_STATE IRW_CONTACT STRAIGHT_TRACK CROSS_SECTION\n");
        return 2;
    }
    try {
        const auto data_root = std::filesystem::path(argv[3]).parent_path().parent_path().parent_path();
        const configuration::VehicleDefinition gz18_definition =
            configuration::LoadVehicleDefinitionFromJsonFile(argv[1]);
        const ReferenceVehicle gz18{gz18_definition,
                                    configuration::LoadResolvedStartupStateFromJsonFile(argv[2]),
                                    configuration::LoadVehicleContactRecordFromJsonFile(argv[3], data_root)};
        const configuration::VehicleDefinition irw_definition =
            configuration::LoadVehicleDefinitionFromJsonFile(argv[4]);
        const ReferenceVehicle irw{irw_definition,
                                   configuration::LoadResolvedStartupStateFromJsonFile(argv[5]),
                                   configuration::LoadVehicleContactRecordFromJsonFile(argv[6], data_root)};

        (void)configuration::BuildVehicleContactTopology(gz18.definition,
                                                         gz18.contact_record.declaration);
        (void)configuration::BuildVehicleContactTopology(irw.definition,
                                                         irw.contact_record.declaration);
        const vehicle_project::ProjectTrack track{
            configuration::LoadTrackGeometryRecordFromJsonFile(argv[7]),
            configuration::LoadTrackCrossSectionFromJsonFile(argv[8])};
        VerifyReferenceVehicle(gz18, track);
        VerifyReferenceVehicle(irw, track);
        VerifyStartupStateBinding(gz18, irw, track);
        std::puts(
            "vehicle project import, generation, start-up pose, grouping and "
            "refusals passed for GZ18 and IRW");
        return 0;
    } catch (const std::exception& error) {
        std::fprintf(stderr, "vehicle project: %s\n", error.what());
        return 1;
    }
}
