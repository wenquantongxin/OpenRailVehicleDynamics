#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <memory>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#include <nlohmann/json.hpp>

#include "orvd/configuration/assemble_mechanical_system.h"
#include "orvd/vehicle_project/resolve_project_assembly_input.h"
#include "orvd/vehicle_project/vehicle_project_file_reading_and_writing.h"
#include "orvd/vehicle_project_editing/vehicle_project_editing_session.h"
#include "orvd/vehicle_simulation/simulation_result_metadata.h"

namespace {
using namespace orvd;
using configuration::AssembledMechanicalSystem;
using configuration::AssembledVehicleSystem;
using configuration::AssembleMechanicalSystem;
using system_assembly::SystemRuntimeContext;
using vehicle_project::InitialStateReferenceFrame;
using vehicle_project::ProjectDocument;
using vehicle_project::ResolveProjectAssemblyInput;
using vehicle_project::SubsystemDefinition;
using vehicle_project::SubsystemInstance;
namespace fs = std::filesystem;

void Require(bool condition, std::string_view message) {
    if (!condition)
        throw std::runtime_error(std::string(message));
}

Eigen::VectorXd ContinuousState(const AssembledVehicleSystem& system,
                                SystemRuntimeContext& context) {
    Eigen::VectorXd state(system.system().continuous_state_size());
    system.system().CopyContinuousState(context, state);
    return state;
}

Eigen::VectorXd InitialRhs(const AssembledVehicleSystem& system, SystemRuntimeContext& context) {
    Eigen::VectorXd rhs(system.system().continuous_state_size());
    system.compiled_plan().CalcStateTimeDerivatives(context, rhs);
    return rhs;
}

std::vector<forces::PointToPointHystereticSpringObservation> Couplers(
    const AssembledVehicleSystem& system, SystemRuntimeContext& context) {
    const auto& forces = system.force_plan();
    std::vector<orvd::forces::PointToPointHystereticSpringObservation> couplers(
        forces.point_to_point_hysteretic_spring_count());
    auto view =
        system.system().GetMultibodyComponentView(context, system.system().multibody_component());
    forces.CalcPointToPointHystereticSpringObservations(view.context(), couplers);
    return couplers;
}

void VerifyEquivalentDocuments(ProjectDocument car, const ProjectDocument& train,
                               const fs::path& root) {
    car.run->track->irregularity = vehicle_project::LibraryIrregularity{"aar5_irregularity"};
    const auto irregularity =
        vehicle_project::ResolveProjectIrregularity(car.run->track->irregularity, root, {});
    auto single = AssembleMechanicalSystem(ResolveProjectAssemblyInput(car, irregularity), root);
    Require(single.vehicle_system->contact_force_plan()->track_irregularity_field() ==
                irregularity.get(),
            "the assembled plan lost the root track irregularity");
    const auto& root_model = single.vehicle_system->model();
    Require(single.vehicle_system->instance_bindings().size() == 1 &&
                root_model.GetRigidBodyName(root_model.GetRigidBody(0)) == "carbody",
            "a standalone root acquired an instance prefix");

    auto three = AssembleMechanicalSystem(ResolveProjectAssemblyInput(train, nullptr), root);
    const auto& system = *three.vehicle_system;
    const auto& contact = *system.contact_force_plan();
    Require(system.instance_bindings().size() == 3 && system.model().num_rigid_bodies() == 51 &&
                system.model().num_generalized_positions() == 171 &&
                system.model().num_generalized_velocities() == 150 &&
                system.force_plan().series_spring_damper_force_state_count() == 6 &&
                contact.carrier_count() == 12 && contact.interface_count() == 24,
            "three-car mechanical dimensions or contact counts");
    car.run->track->irregularity = std::monostate{};
    const auto one = AssembleMechanicalSystem(ResolveProjectAssemblyInput(car, nullptr), root);
    const auto& single_system = *one.vehicle_system;
    const auto& single_model = single_system.model();
    const auto single_rhs = InitialRhs(single_system, *one.initial_context);
    const auto three_rhs = InitialRhs(system, *three.initial_context);
    const int nq = single_model.num_generalized_positions();
    const int nv = single_model.num_generalized_velocities();
    const int nz = single_system.force_plan().series_spring_damper_force_state_count();
    const auto& single_contact = *single_system.contact_force_plan();
    Require(three.body_placements.size() == 3 * one.body_placements.size() &&
                three.wheel_pair_placements.size() == 3 * one.wheel_pair_placements.size() &&
                system.model().num_joints() == 3 * single_model.num_joints(),
            "three-car free-body, wheel-pair or joint count");
    for (int index = 0; index < 3; ++index) {
        const auto prefix = "car_" + std::to_string(index + 1) + ".";
        for (int i = 0; i < single_model.num_rigid_bodies(); ++i) {
            const auto body =
                system.model().GetRigidBody(index * single_model.num_rigid_bodies() + i);
            const auto local_name = single_model.GetRigidBodyName(single_model.GetRigidBody(i));
            Require(system.model().GetRigidBodyName(body) == prefix + std::string(local_name),
                    "three-car body order");
        }
        for (int i = 0; i < single_model.num_joints(); ++i) {
            const auto joint = system.model().GetJoint(index * single_model.num_joints() + i);
            const auto local = single_model.GetJointName(single_model.GetJoint(i));
            Require(system.model().GetJointName(joint) == prefix + std::string(local),
                    "three-car joint order");
        }
        for (int i = 0; i < single_contact.interface_count(); ++i)
            Require(contact.interface_name(index * single_contact.interface_count() + i) ==
                        prefix + std::string(single_contact.interface_name(i)),
                    "three-car contact interface order");
        for (std::size_t i = 0; i < one.wheel_pair_placements.size(); ++i) {
            const auto& local = one.wheel_pair_placements[i];
            const auto ordinal = index * one.wheel_pair_placements.size() + i;
            const auto& placed = three.wheel_pair_placements[ordinal];
            Require(placed.station_reference_body_name == prefix + local.station_reference_body_name &&
                        placed.left_support_force_newtons == local.left_support_force_newtons &&
                        placed.right_support_force_newtons == local.right_support_force_newtons &&
                        placed.track_station_meters == contact.initial_projection_station_meters(ordinal) &&
                        contact.carrier_name(ordinal) == prefix + std::string(single_contact.carrier_name(i)),
                    "three-car wheel pair loads, carrier names or projection anchors");
        }
        for (std::size_t i = 0; i < one.body_placements.size(); ++i) {
            const auto& local = one.body_placements[i];
            const auto& placed = three.body_placements[index * one.body_placements.size() + i];
            Require(placed.body_name == prefix + local.body_name &&
                        placed.track_station_meters == local.track_station_meters - 23.6 * index,
                    "three-car direct station or placement order");
        }
        const auto matches = [&](int single_start, int train_start, int size) {
            return (three_rhs.segment(train_start, size) - single_rhs.segment(single_start, size))
                       .cwiseAbs()
                       .maxCoeff() < 2e-8;
        };
        Require(matches(0, index * nq, nq) && matches(nq, 3 * nq + index * nv, nv) &&
                    matches(nq + nv, 3 * (nq + nv) + index * nz, nz),
                "three-car initial derivatives or q/v/z order differ from the individual car");
    }

    const auto actual = Couplers(system, *three.initial_context);
    Require(actual.size() == 2, "both parent couplers must be registered");
    for (int i = 0; i < 2; ++i) {
        Require(system.force_plan().point_to_point_hysteretic_spring_name(i) ==
                    (i == 0 ? "coupler_12" : "coupler_23"),
                "parent coupler name or order");
        Require(std::abs(actual[i].length_meters - 0.8) < 1e-13 &&
                    std::abs(actual[i].force_newtons) < 1e-6,
                "coupler did not start at neutral length");
    }
}

// In-memory edits below exercise assembly of the same document types as the saved fixtures.
SubsystemInstance Instance(std::string name, SubsystemDefinition definition) {
    return {std::move(name),
            {},
            {},
            std::make_shared<const SubsystemDefinition>(std::move(definition))};
}

vehicle_project::SubsystemInitialOverride Station(std::string target, double meters) {
    return {vehicle_project::ElementKind::kRigidBody,
            std::move(target),
            {{"position_meters", std::array<std::optional<double>, 3>{meters, {}, {}}}}};
}

void CheckBodyPose(const AssembledMechanicalSystem& assembled, const std::string& name,
                   const Eigen::Vector3d& origin, const Eigen::Quaterniond& rotation) {
    const auto& model = assembled.vehicle_system->model();
    const int start = model.GetFreeBodyPositionRange(model.GetRigidBodyByName(name)).start();
    const auto& positions = assembled.initial_context->generalized_positions();
    const Eigen::Quaterniond actual(positions[start], positions[start + 1], positions[start + 2],
                                    positions[start + 3]);
    Require((positions.segment<3>(start + 4) - origin).norm() < 1e-12 &&
                actual.angularDistance(rotation) < 1e-13,
            "incorrect initial pose for " + name);
}

void VerifyMixedCoordinates(ProjectDocument car, SubsystemDefinition cube, const fs::path& root) {
    for (auto& body : car.model.initial_state->free_bodies)
        body.position_meters.x() += 300.0;
    const Eigen::Vector3d world_origin(303.75, 4.0, -1.5);
    const Eigen::Quaterniond world_rotation(0.5, -0.5, 0.5, 0.5);
    auto& world_body = cube.initial_state->free_bodies.front();
    world_body.position_meters = world_origin;
    world_body.rotation_reference_from_body = world_rotation;
    car.model.subsystems.push_back(Instance("cube", std::move(cube)));
    auto assembled = AssembleMechanicalSystem(ResolveProjectAssemblyInput(car, nullptr), root);
    CheckBodyPose(assembled, "cube.body", world_origin, world_rotation);
    const auto& contact = *assembled.vehicle_system->contact_force_plan();
    const auto& bodies = car.model.initial_state->free_bodies;
    Require(assembled.body_placements.size() == bodies.size(),
            "world body included in track placements");
    for (const auto& body : bodies) {
        const auto& position = body.position_meters;
        const auto frame = contact.track_geometry().EvaluateTrackFrame(position.x()).pose();
        const auto& rotation = frame.rotation_inertial_from_track();
        CheckBodyPose(assembled, body.body_name,
                      frame.origin_in_inertial_meters() +
                          rotation * Eigen::Vector3d{0, position.y(), position.z()},
                      Eigen::Quaterniond(rotation) * body.rotation_reference_from_body);
    }
    const auto& declaration = *car.model.contact_declaration;
    Require(contact.carrier_count() == static_cast<int>(declaration.carriers.size()) &&
                contact.interface_count() == static_cast<int>(declaration.interfaces.size()),
            "world instance changed the contact topology");
    for (int i = 0; i < contact.carrier_count(); ++i) {
        const auto& name = contact.carrier_definition(i).body_name;
        const auto body =
            std::ranges::find(bodies, name, &vehicle_project::FreeBodyInitialState::body_name);
        Require(body != bodies.end() &&
                    contact.initial_projection_station_meters(i) == body->position_meters.x() &&
                    assembled.initial_context->wheel_rail_projection_station_hints_meters()[i] ==
                        body->position_meters.x(),
                "initial contact projection is not at the carrier's own station");
    }
    for (int i = 0; i < contact.interface_count(); ++i) {
        Require(contact.interface_definition(i).wheel_body_name ==
                    declaration.interfaces[i].wheel_body_name,
                "contact interface attached to the wrong wheel body");
    }
}

void VerifyNestedStation(ProjectDocument parent, SubsystemDefinition bogie, const fs::path& root) {
    auto& body = bogie.initial_state->free_bodies.front();
    body.position_meters.setZero();
    bogie.initial_state->reference_frame = InitialStateReferenceFrame::kTrack;
    auto inner = Instance("front_bogie", std::move(bogie));
    inner.initial_values.push_back(Station("body", 7.85));
    auto car = parent.model;
    car.subsystems = {std::move(inner)};
    car.vehicle_definition.point_to_point_hysteretic_springs.clear();
    auto outer = Instance("car", std::move(car));
    outer.initial_values.push_back(Station("front_bogie/body", 307.85));
    parent.model.subsystems = {std::move(outer)};
    parent.model.vehicle_definition.point_to_point_hysteretic_springs.clear();
    parent.run->contact.reset();
    const auto assembled =
        AssembleMechanicalSystem(ResolveProjectAssemblyInput(parent, nullptr), root);
    const auto frame = configuration::BuildTrackGeometry(parent.run->track->geometry)
                           .EvaluateTrackFrame(307.85)
                           .pose();
    CheckBodyPose(assembled, "car.front_bogie.body", frame.origin_in_inertial_meters(),
                  Eigen::Quaterniond(frame.rotation_inertial_from_track()));
    Require(assembled.body_placements.size() == 1 &&
                assembled.body_placements.front().track_station_meters == 307.85,
            "outer station override");
}

void RequireRefusal(const ProjectDocument& project, const fs::path& root,
                    std::initializer_list<std::string_view> messages) {
    try {
        (void)AssembleMechanicalSystem(ResolveProjectAssemblyInput(project, nullptr), root);
    } catch (const std::invalid_argument& error) {
        for (auto fragment : messages)
            Require(std::string_view(error.what()).contains(fragment), error.what());
        return;
    }
    throw std::runtime_error("assembly accepted invalid input");
}

void RequirePropertyRefusal(const ProjectDocument& document, const fs::path& root,
                            vehicle_project::ElementReference element, std::string_view property) {
    vehicle_project_editing::VehicleProjectEditingSession session(
        vehicle_project::EditableProject(document), root);
    const auto report = session.CheckMechanics();
    const auto subject = vehicle_project_editing::PropertySubject{element};
    Require(std::ranges::any_of(report.refusals, [&](const auto& refusal) {
                return refusal.subject == subject && refusal.property_name == property;
            }),
            "refusal lost its object address or property: " + element.name + "." +
                std::string(property));
}

void VerifyParentForceState(ProjectDocument parent, SubsystemDefinition cube,
                            const fs::path& root) {
    parent.run->track.reset();
    parent.run->contact.reset();
    auto& model = parent.model;
    model.vehicle_definition.point_to_point_hysteretic_springs.clear();
    model.subsystems = {Instance("left", cube)};
    cube.initial_state->free_bodies.front().position_meters.x() = 2.0;
    model.subsystems.push_back(Instance("right.x", std::move(cube)));
    auto& springs = model.vehicle_definition.series_spring_viscous_dampers;
    springs.emplace_back("first", "left/body", "right.x/body", "lateral", 1e4, 300.0);
    auto& spring = springs.emplace_back(
        "link", "left/body", "right.x/body", "longitudinal", 2e4, 300.0);
    model.initial_state.emplace().series_spring_viscous_dampers = {{"first", 11.0}, {"link", 37.0}};
    auto assembled = AssembleMechanicalSystem(ResolveProjectAssemblyInput(parent, nullptr), root);
    const auto& system = *assembled.vehicle_system;
    const auto& mechanics = system.system();
    const auto force = mechanics.series_spring_damper_force_state_range(
        mechanics.GetSeriesSpringViscousDamperIndexByName("link"));
    Require(system.instance_bindings().size() == 2 &&
                ContinuousState(system, *assembled.initial_context)[force.start()] == 37.0,
            "a parent-owned series force lost its initial value or added a vehicle instance");

    const auto layout = nlohmann::json::parse(vehicle_simulation::SerializeContinuousStateLayout(
        system, ContinuousState(system, *assembled.initial_context)));
    const auto& blocks = layout.at("coordinate_blocks");
    const auto state = std::ranges::find_if(blocks, [](const auto& block) {
        return block.at("owner") == "link" && block.at("family") == "force";
    });
    Require(state != blocks.end() && state->at("internal_state_start") == 1 &&
                state->at("physical_state_start") == force.start() &&
                state->at("internal_state_start") ==
                    force.start() - mechanics.series_spring_damper_force_state_range().start() &&
                state->at("size") == 1 && state->at("unit") == "N",
            "parent-owned series force lost its state index or unit in the result layout");

    // This address has the same dotted spelling as the real endpoint, but a different owner.
    spring.opposite_frame_name = "right/x.body";
    RequireRefusal(parent, root, {"link", "right/x.body", "opposite_frame_name"});
}

void VerifyLocations(ProjectDocument parent, SubsystemDefinition car, SubsystemDefinition cube,
                     const fs::path& root) {
    auto& couplers = parent.model.vehicle_definition.point_to_point_hysteretic_springs;
    couplers.front().opposite_frame_name = "car_2/missing_mount";
    RequirePropertyRefusal(parent, root,
                           {vehicle_project::ElementKind::kPointToPointHystereticSpring, "coupler_12"},
                           "opposite_frame_name");
    couplers.clear();
    auto invalid_body = cube;
    invalid_body.vehicle_definition.rigid_bodies.front().mass_kilograms = 0.0;
    parent.model.subsystems = {Instance("platform.x", std::move(invalid_body))};
    RequirePropertyRefusal(parent, root, {vehicle_project::ElementKind::kRigidBody, "platform.x/body"},
                           "mass_kilograms");
    auto invalid_station = car;
    auto& carriers = invalid_station.contact_declaration->carriers;
    carriers.back().body_name = carriers.front().body_name;
    const auto source = "train/" + carriers.back().carrier_name;
    parent.model.subsystems = {Instance("train", std::move(invalid_station))};
    RequirePropertyRefusal(parent, root, {vehicle_project::ElementKind::kContactCarrier, source},
                           "body_name");

    auto invalid_load = car;
    auto& carrier = invalid_load.contact_declaration->carriers.front();
    auto& support = *std::ranges::find(invalid_load.initial_state->contact_carriers, carrier.carrier_name,
                                      &vehicle_project::CarrierTargetSupportForces::carrier_name);
    for (auto& interface : invalid_load.contact_declaration->interfaces)
        if (interface.carrier_name == carrier.carrier_name)
            interface.carrier_name = "projection";
    carrier.carrier_name = support.carrier_name = "projection";
    support.left_support_force_newtons = -1.0;
    parent.model.subsystems = {Instance("train", std::move(invalid_load))};
    RequirePropertyRefusal(parent, root, {vehicle_project::ElementKind::kContactCarrier, "train/projection"},
                           "initial_state.left_support_force_newtons");

    car.initial_state->reference_frame = InitialStateReferenceFrame::kWorld;
    parent.model.subsystems = {Instance("train", std::move(car))};
    RequireRefusal(parent, root, {"train/front_leading_wheelset", "track"});

    parent.run->track.reset();
    parent.run->contact.reset();
    cube.initial_state->reference_frame = InitialStateReferenceFrame::kTrack;
    parent.model.subsystems = {Instance("platform", cube)};
    RequireRefusal(parent, root, {"platform/body", "track"});

    cube.initial_state->reference_frame = InitialStateReferenceFrame::kWorld;
    auto& stations = cube.vehicle_definition.mechanical_track_station_layout
                         .wheel_pair_station_reference_body_names;
    stations = {"body", "body"};
    parent.model.subsystems = {Instance("platform", cube)};
    RequireRefusal(parent, root, {"platform/body", "repeats"});
    stations.clear();
    cube.visual_definition.reset();
    cube.vehicle_definition.rigid_bodies.front().name = "y";
    cube.initial_state->free_bodies.front().body_name = "y";
    parent.model.subsystems = {Instance("car_1.x", cube)};
    cube.vehicle_definition.rigid_bodies.front().name = "x.y";
    cube.initial_state->free_bodies.front().body_name = "x.y";
    parent.model.subsystems.push_back(Instance("car_1", std::move(cube)));
    RequireRefusal(parent, root, {"car_1.x/y", "car_1/x.y"});
}
}  // namespace

int main(int argc, char** argv) {
    if (argc != 2)
        return 2;
    try {
        const fs::path root(argv[1]);
        const auto fixtures = root / "tests/vehicle_project/subsystems";
        const auto car = vehicle_project::ReadProjectDocument(fixtures / "car.json", root);
        auto train = vehicle_project::ReadProjectDocument(
            root / "vehicle_library/gz18/consists/three_car.json", root);
        train.run = car.run;
        const auto cube = vehicle_project::ReadProjectDocument(
            root /
                "tools/vehicle_modeling_service/project_templates/single_body.vehicle_project.json",
            root);
        VerifyEquivalentDocuments(car, train, root);
        VerifyMixedCoordinates(car, cube.model, root);
        VerifyNestedStation(train, cube.model, root);
        VerifyParentForceState(train, cube.model, root);
        VerifyLocations(train, car.model, cube.model, root);
    } catch (const std::exception& error) {
        std::fprintf(stderr, "%s\n", error.what());
        return 1;
    }
}
