#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <memory>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#include "orvd/configuration/assemble_mechanical_system.h"
#include "orvd/configuration/assembled_vehicle_contact_scenario.h"
#include "orvd/configuration/load_resolved_startup_state.h"
#include "orvd/configuration/load_vehicle_definition.h"
#include "orvd/vehicle_project/resolve_project_assembly_input.h"
#include "orvd/vehicle_project/vehicle_project_file_reading_and_writing.h"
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

void RequireSameBits(const Eigen::VectorXd& a, const Eigen::VectorXd& b, std::string_view what) {
    Require(a.size() == b.size() && std::memcmp(a.data(), b.data(), a.size() * sizeof(double)) == 0,
            what);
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

void CompareAssembly(const AssembledMechanicalSystem& actual,
                     const configuration::AssembledVehicleContactScenario& old) {
    const auto& assembled = *actual.vehicle_system;
    const auto& reference = old.vehicle_system();
    auto& context = *actual.initial_context;
    auto& old_context = old.initial_context().context();
    const auto& model = assembled.model();
    const auto& old_model = reference.model();
    Require(model.num_rigid_bodies() == old_model.num_rigid_bodies(), "rigid body count");
    for (int i = 0; i < model.num_rigid_bodies(); ++i) {
        Require(model.GetRigidBodyName(model.GetRigidBody(i)) ==
                    old_model.GetRigidBodyName(old_model.GetRigidBody(i)),
                "rigid body name or order");
    }
    Require(model.num_joints() == old_model.num_joints(), "joint count");
    for (int i = 0; i < model.num_joints(); ++i) {
        Require(
            model.GetJointName(model.GetJoint(i)) == old_model.GetJointName(old_model.GetJoint(i)),
            "joint name or order");
    }
    const auto state = ContinuousState(assembled, context);
    const auto old_state = ContinuousState(reference, old_context);
    Require(vehicle_simulation::SerializeContinuousStateLayout(assembled, state) ==
                vehicle_simulation::SerializeContinuousStateLayout(reference, old_state),
            "coordinate owners, names or q/v/z ranges differ");
    RequireSameBits(state, old_state, "initial state differs bitwise");
    RequireSameBits(context.nominal_forces(), old_context.nominal_forces(), "initial preloads");
    Require(std::ranges::equal(actual.body_placements, old.initial_context().body_placements(),
                               [](const auto& a, const auto& b) {
                                   return a.body_name == b.body_name &&
                                          a.track_station_meters == b.track_station_meters;
                               }),
            "body placement names, order or direct stations");
    Require(std::ranges::equal(
                actual.wheel_pair_placements, old.initial_context().wheel_pair_placements(),
                [](const auto& a, const auto& b) {
                    return a.station_reference_body_name == b.station_reference_body_name &&
                           a.track_station_meters == b.track_station_meters &&
                           a.left_support_force_newtons == b.left_support_force_newtons &&
                           a.right_support_force_newtons == b.right_support_force_newtons;
                }),
            "wheel pair stations or target support forces");
    const auto& contact = *assembled.contact_force_plan();
    const auto& old_contact = *reference.contact_force_plan();
    Require(contact.carrier_count() == old_contact.carrier_count() &&
                contact.interface_count() == old_contact.interface_count(),
            "contact counts");
    for (int i = 0; i < contact.carrier_count(); ++i) {
        Require(contact.carrier_name(i) == old_contact.carrier_name(i) &&
                    contact.initial_projection_station_meters(i) ==
                        old_contact.initial_projection_station_meters(i),
                "carrier order or projection station differs");
    }
    for (int i = 0; i < contact.interface_count(); ++i) {
        Require(contact.interface_name(i) == old_contact.interface_name(i),
                "interface name or order");
    }
    RequireSameBits(InitialRhs(assembled, context), InitialRhs(reference, old_context),
                    "initial right-hand side differs bitwise");
}

void VerifyEquivalentDocuments(ProjectDocument car, const ProjectDocument& train,
                               const fs::path& root) {
    const auto library = root / "vehicle_library/gz18";
    const auto mechanical =
        configuration::LoadVehicleDefinitionFromJsonFile(library / "vehicle_definition.json");
    const auto startup = configuration::LoadResolvedStartupStateFromJsonFile(
        library / "startup_states/moving_startup_60kmh.json");
    const auto& track = *train.run->track;
    const auto line = configuration::BuildTrackGeometry(track.geometry);
    car.run->track->irregularity = vehicle_project::LibraryIrregularity{"aar5_irregularity"};
    const auto irregularity =
        vehicle_project::ResolveProjectIrregularity(car.run->track->irregularity, root, {});
    const auto reference_car = configuration::AssembleGz18ContactScenario(
        mechanical, startup, line, root, track.cross_section,
        std::make_unique<wheel_rail_contact::TrackIrregularityField>(*irregularity));
    auto single = AssembleMechanicalSystem(ResolveProjectAssemblyInput(car, irregularity), root);
    CompareAssembly(single, *reference_car);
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
    Require(three.body_placements.size() == 3 * one.body_placements.size(), "free-body count");
    for (int index = 0; index < 3; ++index) {
        const auto prefix = "car_" + std::to_string(index + 1) + ".";
        for (int i = 0; i < single_model.num_rigid_bodies(); ++i) {
            const auto body =
                system.model().GetRigidBody(index * single_model.num_rigid_bodies() + i);
            const auto local_name = single_model.GetRigidBodyName(single_model.GetRigidBody(i));
            Require(system.model().GetRigidBodyName(body) == prefix + std::string(local_name),
                    "three-car body order");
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

void VerifyParentForceState(ProjectDocument parent, SubsystemDefinition cube,
                            const fs::path& root) {
    parent.run->track.reset();
    parent.run->contact.reset();
    auto& model = parent.model;
    model.vehicle_definition.point_to_point_hysteretic_springs.clear();
    model.subsystems = {Instance("left", cube)};
    cube.initial_state->free_bodies.front().position_meters.x() = 2.0;
    model.subsystems.push_back(Instance("right.x", std::move(cube)));
    auto& spring = model.vehicle_definition.series_spring_viscous_dampers.emplace_back(
        "link", "left/body", "right.x/body", "longitudinal", 2e4, 300.0);
    model.initial_state.emplace().series_spring_viscous_dampers.push_back({"link", 37.0});
    auto assembled = AssembleMechanicalSystem(ResolveProjectAssemblyInput(parent, nullptr), root);
    const auto& system = *assembled.vehicle_system;
    const auto& mechanics = system.system();
    const auto force = mechanics.series_spring_damper_force_state_range(
        mechanics.GetSeriesSpringViscousDamperIndexByName("link"));
    Require(system.instance_bindings().size() == 2 &&
                ContinuousState(system, *assembled.initial_context)[force.start()] == 37.0,
            "a parent-owned series force lost its initial value or added a vehicle instance");

    // This address has the same dotted spelling as the real endpoint, but a different owner.
    spring.opposite_frame_name = "right/x.body";
    RequireRefusal(parent, root, {"link", "right/x.body", "opposite_frame_name"});
}

void VerifyLocations(ProjectDocument parent, SubsystemDefinition car, SubsystemDefinition cube,
                     const fs::path& root) {
    parent.model.vehicle_definition.point_to_point_hysteretic_springs.clear();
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
