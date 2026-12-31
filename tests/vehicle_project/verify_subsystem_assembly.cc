#include <algorithm>
#include <array>
#include <cmath>
#include <concepts>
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
#include "simulation_settings_editing.h"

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
    forces.CalcPointToPointHystereticSpringObservations(view.context(), context.nominal_forces(), couplers);
    return couplers;
}

void VerifyEquivalentDocuments(ProjectDocument car, const ProjectDocument& train,
                               const fs::path& root) {
    car.run->track->irregularity = vehicle_project::LibraryIrregularity{"aar5_irregularity"};
    const auto irregularity =
        vehicle_project::ResolveProjectIrregularity(car.run->track->irregularity, root, {});
    auto single = AssembleMechanicalSystem(ResolveProjectAssemblyInput(car, irregularity));
    Require(single.vehicle_system->wheel_rail_contact_force_plan()->track_irregularity_field() ==
                irregularity.get(),
            "the assembled plan lost the root track irregularity");
    const auto& root_model = single.vehicle_system->model();
    Require(single.vehicle_system->instance_bindings().size() == 1 &&
                root_model.GetRigidBodyName(root_model.GetRigidBody(0)) == "carbody",
            "a standalone root acquired an instance prefix");

    auto input = ResolveProjectAssemblyInput(train, nullptr);
    auto three = AssembleMechanicalSystem(input);
    input.blocks.front().point_to_point_hysteretic_springs.pop_back();
    bool refused = false;
    try {
        (void)AssembleMechanicalSystem(input);
    } catch (const std::invalid_argument& error) {
        refused = std::string_view(error.what()).contains("coupler_23");
    }
    Require(refused, "a coupler without a nominal force is ready to run");
    const auto& system = *three.vehicle_system;
    Require(system.force_plan().required_step_times_seconds().empty(),
            "three-car consist must not request time stops");
    const auto& contact = *system.wheel_rail_contact_force_plan();
    Require(system.instance_bindings().size() == 3 && system.model().num_rigid_bodies() == 51 &&
                system.model().num_generalized_positions() == 171 &&
                system.model().num_generalized_velocities() == 150 &&
                system.force_plan().series_spring_damper_force_state_count() == 6 &&
                contact.carrier_count() == 12 && contact.interface_count() == 24,
            "three-car mechanical dimensions or contact counts");
    car.run->track->irregularity = std::monostate{};
    const auto one = AssembleMechanicalSystem(ResolveProjectAssemblyInput(car, nullptr));
    const auto& single_system = *one.vehicle_system;
    const auto& single_model = single_system.model();
    const auto single_rhs = InitialRhs(single_system, *one.initial_context);
    const auto three_rhs = InitialRhs(system, *three.initial_context);
    const int nq = single_model.num_generalized_positions();
    const int nv = single_model.num_generalized_velocities();
    const int nz = single_system.force_plan().series_spring_damper_force_state_count();
    const auto& single_contact = *single_system.wheel_rail_contact_force_plan();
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
    return {std::move(name), std::move(definition)};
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

void VerifyMixedCoordinates(ProjectDocument car, SubsystemDefinition cube) {
    for (auto& body : car.model.initial_state->free_bodies)
        body.position_meters.x() += 300.0;
    const Eigen::Vector3d world_origin(303.75, 4.0, -1.5);
    const Eigen::Quaterniond world_rotation(0.5, -0.5, 0.5, 0.5);
    auto& world_body = cube.initial_state->free_bodies.front();
    world_body.position_meters = world_origin;
    world_body.rotation_reference_from_body = world_rotation;
    car.model.subsystems.push_back(Instance("cube", std::move(cube)));
    auto assembled = AssembleMechanicalSystem(ResolveProjectAssemblyInput(car, nullptr));
    CheckBodyPose(assembled, "cube.body", world_origin, world_rotation);
    const auto& contact = *assembled.vehicle_system->wheel_rail_contact_force_plan();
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
    const auto& declaration = *car.model.wheel_rail_contact_declaration;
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

void VerifyNestedStation(ProjectDocument parent, SubsystemDefinition bogie) {
    auto& body = bogie.initial_state->free_bodies.front();
    body.position_meters.setZero();
    bogie.initial_state->reference_frame = InitialStateReferenceFrame::kTrack;
    auto inner = Instance("front_bogie", std::move(bogie));
    inner.model.initial_state->free_bodies.at(0).position_meters.x() = 7.85;
    auto car = parent.model;
    car.subsystems = {std::move(inner)};
    car.vehicle_definition.force_elements.point_to_point_hysteretic_springs.clear();
    car.initial_state->point_to_point_hysteretic_springs.clear();
    auto outer = Instance("car", std::move(car));
    outer.model.subsystems.at(0).model.initial_state->free_bodies.at(0).position_meters.x() = 307.85;
    parent.model.subsystems = {std::move(outer)};
    parent.model.vehicle_definition.force_elements.point_to_point_hysteretic_springs.clear();
    parent.model.initial_state->point_to_point_hysteretic_springs.clear();
    parent.run->wheel_rail_contact.reset();
    const auto assembled =
        AssembleMechanicalSystem(ResolveProjectAssemblyInput(parent, nullptr));
    Require(vehicle_project_editing::internal::ProjectIntegrationStates(parent.model) ==
                configuration::DescribeIntegrationStates(assembled.vehicle_system->system()),
            "nested subsystem state families must agree before and after assembly");
    const auto frame = configuration::BuildTrackGeometry(parent.run->track->geometry)
                           .EvaluateTrackFrame(307.85)
                           .pose();
    CheckBodyPose(assembled, "car.front_bogie.body", frame.origin_in_inertial_meters(),
                  Eigen::Quaterniond(frame.rotation_inertial_from_track()));
    Require(assembled.body_placements.size() == 1 &&
                assembled.body_placements.front().track_station_meters == 307.85,
            "outer station override");
}

void RequireRefusal(const ProjectDocument& project,
                    std::initializer_list<std::string_view> messages) {
    try {
        (void)AssembleMechanicalSystem(ResolveProjectAssemblyInput(project, nullptr));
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

void VerifyInstanceAngleChannels(ProjectDocument project) {
    SubsystemDefinition mount;
    auto& mechanics = mount.vehicle_definition;
    mechanics.vehicle_name = "mount";
    mechanics.mechanical_definition_identifier = "mount";
    mechanics.angle_driven_frames.push_back(
        {.name = "pivot", .parent_frame_name = "world", .angle_channel_name = "angle"});
    project.model.subsystems = {Instance("west", mount), Instance("east", mount)};

    const auto assembled = AssembleMechanicalSystem(ResolveProjectAssemblyInput(project, nullptr));
    const auto& model = assembled.vehicle_system->model();
    const auto& system = assembled.vehicle_system->system();
    auto& context = *assembled.initial_context;
    const auto names = model.angle_parameter_names();
    Require(names.size() == 2 && names[0] == "west.angle" && names[1] == "east.angle",
            "angle channel order or instance scope differs from the declarations");
    const std::array angles{0.375, -0.625};
    system.SetHeldInputs(context, {.angles_radians = angles});
    const auto view = system.GetMultibodyComponentView(context, system.multibody_component());
    const std::array frames{"west.pivot", "east.pivot"};
    for (std::size_t i = 0; i < angles.size(); ++i) {
        const auto pose = model.CalcPoseInWorld(view.context(), model.GetFrameByName(frames[i]));
        const Eigen::Vector3d expected(std::cos(angles[i]), std::sin(angles[i]), 0.0);
        Require((pose.rotation() * Eigen::Vector3d::UnitX() - expected).norm() <= 1e-8,
                "same-named angle parameters in two instances must act independently");
    }

    auto& west = project.model.subsystems.front().model.vehicle_definition;
    auto& pivot = west.angle_driven_frames.front();
    pivot.name = "world";
    RequireRefusal(project, {"west/world", "world"});
    pivot.name = "pivot";
    pivot.angle_channel_name = "west/angle";
    RequireRefusal(project, {"angle_channel_name", "west/angle", "local name"});
    pivot.angle_channel_name = "angle";
    project.model.vehicle_definition.angle_driven_frames.push_back(
        {.name = "duplicate", .parent_frame_name = "body", .angle_channel_name = "west.angle"});
    RequireRefusal(project, {"west.angle", "west/angle"});
    project.model.vehicle_definition.angle_driven_frames.clear();
    auto slider = project.model.vehicle_definition.rigid_bodies.front();
    slider.name = "slider";
    slider.moves_freely_in_world = false;
    west.rigid_bodies.push_back(slider);
    west.prismatic_joints.push_back({"lift", "pivot", "slider"});
    RequireRefusal(project, {"initial_state.prismatic_joints", "west/lift"});
}

void VerifyParentForceState(ProjectDocument parent, SubsystemDefinition cube) {
    parent.run->track.reset();
    parent.run->wheel_rail_contact.reset();
    auto& model = parent.model;
    model.vehicle_definition.force_elements.point_to_point_hysteretic_springs.clear();
    auto& vehicle = cube.vehicle_definition;
    auto child = vehicle.rigid_bodies.front();
    child.moves_freely_in_world = false;
    for (const char* name : {"rotor", "tip"}) {
        child.name = name;
        vehicle.rigid_bodies.push_back(child);
    }
    vehicle.revolute_joints.push_back({"hinge", "body", "rotor", {0.0, 3.0, 0.0}});
    vehicle.force_elements.revolute_spring_dampers.push_back(
        {"return", "hinge", {2.0, 0.1, 1.2, 0.3}});
    vehicle.ball_rpy_joints.push_back({"pivot", "rotor", "tip"});
    cube.initial_state->revolute_joints.push_back({"hinge", 0.25});
    cube.initial_state->ball_rpy_joints.push_back({"pivot"});
    model.subsystems = {Instance("left", cube)};
    cube.initial_state->free_bodies.front().position_meters.x() = 2.0;
    cube.initial_state->revolute_joints.front().position_radians = -0.25;
    model.subsystems.push_back(Instance("right.x", std::move(cube)));
    auto& springs = model.vehicle_definition.force_elements.series_spring_viscous_dampers;
    springs.emplace_back("first", "left/body", "right.x/body", "lateral",
                         forces::SeriesSpringViscousDamperParameters{1e4, 300.0});
    auto& spring = springs.emplace_back("link", "left/body", "right.x/body", "longitudinal",
                                        forces::SeriesSpringViscousDamperParameters{2e4, 300.0});
    model.initial_state.emplace().series_spring_viscous_dampers = {{"first", 11.0}, {"link", 37.0}};
    auto assembled = AssembleMechanicalSystem(ResolveProjectAssemblyInput(parent, nullptr));
    const auto& system = *assembled.vehicle_system;
    const auto& mechanics = system.system();
    const auto rest = Eigen::VectorXd::Zero(system.model().num_generalized_velocities());
    const auto balance =
        system.compiled_plan().CalcGeneralizedForceBalance(*assembled.initial_context, rest);
    for (int i : {0, 1}) {
        const std::string prefix = i == 0 ? "left." : "right.x.";
        const auto hinge = system.model().GetJointByName(prefix + "hinge");
        const int v = system.model().GetJointVelocityRange(hinge).start();
        Require(system.force_plan().revolute_spring_damper_name(i) == prefix + "return" &&
                    std::abs(balance.vehicle[v] - (i == 0 ? 2.2 : 3.2)) < 1e-12,
                "each instance applies its spring torque about its own normalized hinge axis");
    }
    const auto declared = vehicle_project_editing::internal::ProjectIntegrationStates(model);
    Require(declared == configuration::IntegrationStateFamilies{
                            .translation = 2, .angle = 4, .quaternion = 2, .series_force = 2} &&
                declared == configuration::DescribeIntegrationStates(mechanics),
            "each instance must contribute its coordinate blocks and the parent its series forces");
    const auto force = mechanics.series_spring_damper_force_state_range(
        mechanics.GetSeriesSpringViscousDamperIndexByName("link"));
    Require(system.instance_bindings().size() == 2 &&
                ContinuousState(system, *assembled.initial_context)[force.start()] == 37.0,
            "a parent-owned series force lost its initial value or added a vehicle instance");

    auto initial = ContinuousState(system, *assembled.initial_context);
    const auto quaternion_start = [&](const char* name) {
        const auto& multibody = system.model();
        return multibody.GetFreeBodyPositionRange(multibody.GetRigidBodyByName(name)).start();
    };
    initial[quaternion_start("left.body")] = 2.0;
    initial[quaternion_start("right.x.body")] = 3.0;
    const auto layout = nlohmann::json::parse(
        vehicle_simulation::SerializeContinuousStateLayout(system, initial));
    const auto& blocks = layout.at("coordinate_blocks");
    const auto& norms = layout.at("initial_quaternion_norms");
    const auto require_block = [&](int i, const std::string& owner, const char* kind) {
        const auto& block = blocks.at(i);
        Require(block.at("owner") == owner && block.at("joint_kind") == kind,
                "unexpected coordinate block for " + owner);
    };
    Require(blocks.size() == 10 && norms.size() == 2, "subsystem coordinate block or norm count");
    for (int i = 0; i < 2; ++i) {
        const std::string prefix = i == 0 ? "left." : "right.x.";
        require_block(2 * i, prefix + "body", "free_quaternion");
        require_block(2 * i + 1, prefix + "body", "free_translation");
        require_block(4 + 2 * i, prefix + "hinge", "revolute");
        require_block(5 + 2 * i, prefix + "pivot", "ball_rpy");
        const auto& ball = blocks.at(5 + 2 * i);
        Require(ball.at("physical_velocity_kind") == "angular_velocity" &&
                    ball.at("physical_velocity_expression_frame") == "parent_joint_frame",
                "Ball-RPY velocity must be physical angular velocity in its parent frame");
        const auto& orientation = blocks.at(2 * i);
        Require(norms.at(i).at("body_name") == prefix + "body" &&
                    norms.at(i).at("coordinate_start") == orientation.at("coordinate_start") &&
                    norms.at(i).at("initial_norm") == 2.0 + i &&
                    orientation.at("scale_multiplier") == 2.0 + i,
                "subsystem lost its stored quaternion norm");
    }
    require_block(8, "first", "series_force");
    require_block(9, "link", "series_force");
    const auto& state = blocks.back();
    Require(state.at("family") == "series_force" && state.at("internal_state_start") == 1 &&
                state.at("physical_state_start") == force.start() &&
                state.at("internal_state_start") ==
                    force.start() - mechanics.series_spring_damper_force_state_range().start() &&
                state.at("size") == 1 && state.at("unit") == "N",
            "parent-owned series force lost its state index or unit in the result layout");

    // This address has the same dotted spelling as the real endpoint, but a different owner.
    spring.opposite_frame_name = "right/x.body";
    RequireRefusal(parent, {"link", "right/x.body", "opposite_frame_name"});
}

void VerifyPrescribedForceAddresses(ProjectDocument project) {
    auto& root = project.model;
    root.subsystems = {Instance("left", root), Instance("right", root)};
    auto& left = root.subsystems.front().model;
    left.subsystems.push_back(Instance("tip", left));
    left.subsystems.front().model.initial_state->free_bodies.front().position_meters.x() = 2;
    root.vehicle_definition.force_elements.prescribed_forces = {
        {"push", "world", "left/tip/body", {{1, 0, 0}, 1.0}},
        {"pull", "world", "right/body", {{1, 0, 0}, -1.0}}};
    const auto assembled = AssembleMechanicalSystem(ResolveProjectAssemblyInput(project, nullptr));
    const auto& system = assembled.vehicle_system->system();
    const auto view = system.GetMultibodyComponentView(*assembled.initial_context,
                                                       system.multibody_component());
    std::array<forces::PrescribedForceObservation, 2> loads;
    assembled.vehicle_system->force_plan().CalcPrescribedForceObservations(
        0, view.context(), loads);
    Require(loads[0].application_point_in_world_meters.x() == 2 &&
                loads[1].application_point_in_world_meters.x() == 0,
            "loads must act at the addressed instances of the same body");
}

// Hinges with the same name have different axes and angles in different instances.
void VerifyDescendantSpringTorques(ProjectDocument project) {
    auto& root = project.model;
    auto rotor = root.vehicle_definition.rigid_bodies.front();
    rotor.name = "rotor";
    rotor.moves_freely_in_world = false;
    root.vehicle_definition.rigid_bodies.push_back(rotor);
    root.vehicle_definition.revolute_joints.push_back({"hinge", "body", "rotor", {0, 1, 0}});
    root.initial_state->revolute_joints.push_back({"hinge", 0.25});
    root.subsystems = {Instance("left", root), Instance("right", root)};
    auto& left = root.subsystems.front().model;
    left.subsystems.push_back(Instance("tip", left));
    auto& tip = left.subsystems.front().model;
    tip.vehicle_definition.revolute_joints.front().axis_in_parent_frame = {0, 0, -3};
    tip.initial_state->revolute_joints.front().position_radians = -0.5;
    auto& right = root.subsystems.back().model;
    right.vehicle_definition.revolute_joints.front().axis_in_parent_frame = {2, 0, 0};
    right.initial_state->revolute_joints.front().position_radians = 0.75;

    auto& springs = root.vehicle_definition.force_elements.revolute_spring_dampers;
    springs = {{"local", "hinge", {2}}, {"deep", "left/tip/hinge", {2}},
               {"side", "right/hinge", {2}}};
    right.vehicle_definition.force_elements.revolute_spring_dampers.push_back(springs.front());
    auto& assist = left.vehicle_definition.force_elements.revolute_spring_dampers.emplace_back();
    assist.name = "assist";
    assist.joint_name = "tip/hinge";
    assist.parameters.additional_torque_newton_meters = 3.0;
    const auto assembled = AssembleMechanicalSystem(ResolveProjectAssemblyInput(project, nullptr));
    const auto& system = *assembled.vehicle_system;
    const auto& model = system.model();
    const auto balance = system.compiled_plan().CalcGeneralizedForceBalance(
        *assembled.initial_context, Eigen::VectorXd::Zero(model.num_generalized_velocities()));
    Eigen::VectorXd expected = Eigen::VectorXd::Zero(model.num_generalized_velocities());
    const auto torque = [&](const char* joint) -> double& {
        return expected[model.GetJointVelocityRange(model.GetJointByName(joint)).start()];
    };
    torque("hinge") = -0.5;
    torque("left.tip.hinge") = 4.0;
    torque("right.hinge") = -3.0;
    Require(balance.vehicle.isApprox(expected, 1e-12),
            "spring torques must act on the addressed hinges about their own axes");
    const std::array names{"local", "right.local", "deep", "side", "left.assist"};
    for (std::size_t i = 0; i < names.size(); ++i)
        Require(system.force_plan().revolute_spring_damper_name(i) == names[i],
                "spring order or declaring instance changed");

    for (const auto* address : {"../hinge", "right/hinge", "tip.hinge", "tip/missing"}) {
        assist.joint_name = address;
        RequireRefusal(project, {"left/assist", "joint_name", address});
    }
}

// A parent holds the cubes of two instances together by their origins. And: a constraint is refused
// at the frame it does not find, and beside wheel-rail contact.
void VerifyParentConstraint(ProjectDocument train, SubsystemDefinition cube) {
    auto parent = train;
    parent.run->track.reset();
    parent.run->wheel_rail_contact.reset();
    auto& model = parent.model;
    model.vehicle_definition.force_elements.point_to_point_hysteretic_springs.clear();
    model.initial_state.emplace();
    model.subsystems = {Instance("left", cube), Instance("right", cube)};
    auto& tie = model.vehicle_definition.frame_pair_constraints.emplace_back();
    tie.name = "tie";
    tie.first_frame_name = "left/body";
    tie.second_frame_name = "right/body";
    const auto assembled = AssembleMechanicalSystem(ResolveProjectAssemblyInput(parent, nullptr));
    const auto* constraints = assembled.vehicle_system->constraints();
    Require(constraints != nullptr && constraints->equation_count() == 3 &&
                assembled.start_on_constraints &&
                assembled.start_on_constraints->positions.equation_name.starts_with("tie along"),
            "a parent's constraint between two instances was not assembled and closed");
    tie.second_frame_name = "right/nobody";
    RequireRefusal(parent, {"tie", "second_frame_name", "right/nobody"});

    // Each parent numbers its own connections from zero, including couplings.
    auto rotor = cube.vehicle_definition.rigid_bodies.front();
    rotor.name = "rotor";
    rotor.moves_freely_in_world = false;
    cube.vehicle_definition.rigid_bodies.push_back(rotor);
    cube.vehicle_definition.revolute_joints.push_back({"hinge", "body", "rotor"});
    cube.initial_state->revolute_joints.push_back({"hinge"});
    model.subsystems = {Instance("left", cube), Instance("right", cube)};
    model.vehicle_definition.coordinate_couplings.push_back(
        {"gears", {{"left/hinge", 3.0}, {"right/hinge", 1.0}}, 0.0, 1});
    tie.second_frame_name = "right/body";
    tie.constraint_order = 2;
    tie.may_be_redundant = true;
    model.vehicle_definition.distance_constraints.push_back(
        {"link", "left/body", "right/body", 0.5, 0});
    auto pair = model;
    model.vehicle_definition.frame_pair_constraints.clear();
    model.vehicle_definition.distance_constraints.clear();
    model.vehicle_definition.coordinate_couplings.clear();
    model.subsystems = {Instance("a", pair), Instance("b", pair)};
    const auto input = ResolveProjectAssemblyInput(parent, nullptr);
    std::size_t index = 0;
    configuration::VisitConstraintsInOrder(input.connections, [&]<class Record>(const Record& row) {
        const std::string prefix = index < 3 ? "a/" : "b/";
        const std::array expected{"link", "gears", "tie"};
        Require(row.constraint_order == index && row.name == prefix + expected[index % 3],
                "parent constraints were interleaved");
        Require(row.may_be_redundant == (index % 3 == 2),
                "a connection lost its own permission");
        if constexpr (std::same_as<Record, configuration::VehicleCoordinateCouplingDefinition>) {
            Require(row.terms.size() == 2 && row.terms[0].joint_name == prefix + "left/hinge" &&
                        row.terms[1].joint_name == prefix + "right/hinge",
                    "coupling terms resolved in the wrong instance");
        } else {
            Require(row.first_frame_name == prefix + "left/body" &&
                        row.second_frame_name == prefix + "right/body",
                    "parent endpoints resolved in the wrong instance");
        }
        ++index;
    });
    Require(index == 6, "missing parent constraints");

    // Two levels down. A constraint in the joint name space is not a joint.
    auto& drive = model.vehicle_definition.coordinate_couplings.emplace_back();
    drive.name = "drive";
    drive.terms = {{"a/left/hinge", 1.0}, {"b/right/hinge", -1.0}};
    for (auto& group : model.subsystems) {
        group.model.vehicle_definition.frame_pair_constraints.clear();
        group.model.vehicle_definition.distance_constraints.clear();
    }
    const auto system = AssembleMechanicalSystem(ResolveProjectAssemblyInput(parent, nullptr));
    Require(system.vehicle_system->constraints() &&
                system.vehicle_system->constraints()->equation_count() == 3,
            "cross-instance couplings were not assembled");
    auto& springs = model.vehicle_definition.force_elements.revolute_spring_dampers;
    springs.push_back({"assist", "a/gears", {}});
    RequireRefusal(parent, {"assist", "a/gears", "revolute joint"});
    springs.clear();
    drive.terms.front().joint_name = "a/gears";
    RequireRefusal(parent, {"drive", "a/gears", "revolute or prismatic"});
    drive.terms.front().joint_name = "missing/left/hinge";
    RequireRefusal(parent, {"drive", "missing/left/hinge"});

    // On rails as well: a rigid link where the first coupler lies at its own length.
    const auto coupler =
        train.model.vehicle_definition.force_elements.point_to_point_hysteretic_springs.front();
    auto& link = train.model.vehicle_definition.distance_constraints.emplace_back();
    link.name = "link";
    link.first_frame_name = coupler.reference_frame_name;
    link.second_frame_name = coupler.opposite_frame_name;
    link.distance_meters = coupler.parameters.nominal_length_meters;
    const auto linked = AssembleMechanicalSystem(ResolveProjectAssemblyInput(train, nullptr));
    Require(linked.vehicle_system->wheel_rail_contact_force_plan() &&
                linked.vehicle_system->constraints() &&
                linked.vehicle_system->constraints()->equation_count() == 1,
            "a constraint between cars on rails was not assembled");
}

void VerifyLocations(ProjectDocument parent, SubsystemDefinition car, SubsystemDefinition cube,
                     const fs::path& root) {
    auto& couplers =
        parent.model.vehicle_definition.force_elements.point_to_point_hysteretic_springs;
    couplers.front().opposite_frame_name = "car_2/missing_mount";
    RequirePropertyRefusal(parent, root,
                           {vehicle_project::ElementKind::kPointToPointHystereticSpring, "coupler_12"},
                           "opposite_frame_name");
    couplers.clear();
    parent.model.initial_state->point_to_point_hysteretic_springs.clear();
    auto invalid_body = cube;
    invalid_body.vehicle_definition.rigid_bodies.front().mass_kilograms = 0.0;
    parent.model.subsystems = {Instance("platform.x", std::move(invalid_body))};
    RequirePropertyRefusal(parent, root, {vehicle_project::ElementKind::kRigidBody, "platform.x/body"},
                           "mass_kilograms");
    auto invalid_station = car;
    auto& carriers = invalid_station.wheel_rail_contact_declaration->carriers;
    carriers.back().body_name = carriers.front().body_name;
    const auto source = "train/" + carriers.back().carrier_name;
    parent.model.subsystems = {Instance("train", std::move(invalid_station))};
    RequirePropertyRefusal(parent, root, {vehicle_project::ElementKind::kContactCarrier, source},
                           "body_name");

    auto invalid_load = car;
    auto& carrier = invalid_load.wheel_rail_contact_declaration->carriers.front();
    auto& support = *std::ranges::find(invalid_load.initial_state->contact_carriers, carrier.carrier_name,
                                      &vehicle_project::CarrierTargetSupportForces::carrier_name);
    for (auto& interface : invalid_load.wheel_rail_contact_declaration->interfaces)
        if (interface.carrier_name == carrier.carrier_name)
            interface.carrier_name = "projection";
    carrier.carrier_name = support.carrier_name = "projection";
    support.left_support_force_newtons = -1.0;
    parent.model.subsystems = {Instance("train", std::move(invalid_load))};
    RequirePropertyRefusal(parent, root, {vehicle_project::ElementKind::kContactCarrier, "train/projection"},
                           "initial_state.left_support_force_newtons");

    car.initial_state->reference_frame = InitialStateReferenceFrame::kWorld;
    parent.model.subsystems = {Instance("train", std::move(car))};
    RequireRefusal(parent, {"train/front_leading_wheelset", "track"});

    parent.run->track.reset();
    parent.run->wheel_rail_contact.reset();
    cube.initial_state->reference_frame = InitialStateReferenceFrame::kTrack;
    parent.model.subsystems = {Instance("platform", cube)};
    RequireRefusal(parent, {"platform/body", "track"});

    cube.initial_state->reference_frame = InitialStateReferenceFrame::kWorld;
    auto& stations = cube.vehicle_definition.mechanical_track_station_layout
                         .wheel_pair_station_reference_body_names;
    stations = {"body", "body"};
    parent.model.subsystems = {Instance("platform", cube)};
    RequireRefusal(parent, {"platform/body", "repeats"});
    stations.clear();
    cube.visual_definition.reset();
    cube.vehicle_definition.rigid_bodies.front().name = "y";
    cube.initial_state->free_bodies.front().body_name = "y";
    parent.model.subsystems = {Instance("car_1.x", cube)};
    cube.vehicle_definition.rigid_bodies.front().name = "x.y";
    cube.initial_state->free_bodies.front().body_name = "x.y";
    parent.model.subsystems.push_back(Instance("car_1", std::move(cube)));
    RequireRefusal(parent, {"car_1.x/y", "car_1/x.y"});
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
                "apps/vehicle_modeling_web/project_templates/single_body.vehicle_project.json",
            root);
        VerifyEquivalentDocuments(car, train, root);
        VerifyMixedCoordinates(car, cube.model);
        VerifyNestedStation(train, cube.model);
        VerifyInstanceAngleChannels(cube);
        VerifyParentForceState(train, cube.model);
        VerifyPrescribedForceAddresses(cube);
        VerifyDescendantSpringTorques(cube);
        VerifyParentConstraint(train, cube.model);
        VerifyLocations(train, car.model, cube.model, root);
    } catch (const std::exception& error) {
        std::fprintf(stderr, "%s\n", error.what());
        return 1;
    }
}
