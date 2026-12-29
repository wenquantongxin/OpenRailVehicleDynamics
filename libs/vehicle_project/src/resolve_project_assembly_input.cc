#include "orvd/vehicle_project/resolve_project_assembly_input.h"

#include <algorithm>
#include <concepts>
#include <map>
#include <span>
#include <stdexcept>
#include <utility>

#include "orvd/forces/vehicle_force_plan.h"
#include "project_assembly_declarations.h"
#include "record_validation_error.h"
#include "vehicle_definition_validation.h"

namespace orvd::vehicle_project {
namespace {

namespace cfg = configuration;

template <typename Visit>
void VisitMechanicalJointFamilies(Visit visit) {
    visit(&cfg::VehicleDefinition::weld_joints);
    visit(&cfg::VehicleDefinition::revolute_joints);
    visit(&cfg::VehicleDefinition::ball_rpy_joints);
    visit(&cfg::VehicleDefinition::prismatic_joints);
}

template <typename Visit>
void VisitMechanicalForceFamilies(Visit visit) {
    visit(&cfg::VehicleForceElementDefinitions::translational_spring_dampers);
    visit(&cfg::VehicleForceElementDefinitions::roll_spring_damper_couples);
    visit(&cfg::VehicleForceElementDefinitions::series_spring_viscous_dampers);
    visit(&cfg::VehicleForceElementDefinitions::point_to_point_series_spring_bilinear_dampers);
    visit(&cfg::VehicleForceElementDefinitions::saturated_piecewise_linear_dampers);
    visit(&cfg::VehicleForceElementDefinitions::reference_frame_linear_bushings);
    visit(&cfg::VehicleForceElementDefinitions::point_to_point_linear_spring_dampers);
    visit(&cfg::VehicleForceElementDefinitions::point_to_point_hysteretic_springs);
}

// Index the actual solver namespace while retaining the source spelling. An
// endpoint must match its source address even if another address gives the same dotted name.
class ObjectNames {
  public:
    void Declare(const std::string& address, bool shared = false) {
        const auto [found, inserted] =
            solver_names_.emplace(cfg::SolverObjectName(address), address);
        if (!inserted && !(shared && found->second == address))
            throw std::invalid_argument("object addresses '" + found->second + "' and '" + address +
                                        "' both declare solver name '" + found->first + "'");
    }

    std::string Resolve(const std::string& scope, const std::string& relative,
                        cfg::internal::RecordLocation owner) const {
        auto address = SubsystemObjectAddress(scope, relative);
        RequireDeclared(address, owner);
        return address;
    }

    void RequireLocalInitial(const std::string& scope, const std::string& address,
                             std::type_index record_type) const {
        // Initial-state rows already carry their declaring scope. Only initial_values
        // can reach into a descendant's specification.
        if (address.find('/', scope.empty() ? 0 : scope.size() + 1) != std::string::npos)
            throw std::invalid_argument("initial_state for '" + address +
                                        "' must be declared in its own definition");
        RequireDeclared(address, {record_type, address, {}});
    }

  private:
    void RequireDeclared(const std::string& address, const cfg::internal::RecordLocation& owner) const {
        const auto found = solver_names_.find(cfg::SolverObjectName(address));
        if (found == solver_names_.end() || found->second != address)
            throw cfg::internal::RecordValidationError(
                owner.record_type, owner.record_name,
                "'" + owner.record_name + "' " + owner.field_name + " refers to undeclared object '" +
                    address + "'", owner.field_name);
    }
    std::map<std::string, std::string> solver_names_;
};

std::string LocalObjectAddress(const std::string& path, const std::string& name,
                           const cfg::internal::RecordLocation& owner) {
    if (auto error = ProjectLocalNameError(name))
        throw cfg::internal::RecordValidationError(owner.record_type, owner.record_name,
            "'" + owner.record_name + "' " + owner.field_name + " '" + name + "': " +
                std::string(*error), owner.field_name);
    return SubsystemObjectAddress(path, name);
}

struct AssemblyNames {
    ObjectNames frames, joints, forces, carriers, interfaces, tyres, angle_channels;

    std::map<std::string, const cfg::VehicleDefinition*> models;

    std::string Frame(const std::string& scope, const std::string& relative,
                      cfg::internal::RecordLocation field, cfg::FrameUse use) const {
        const auto slash = relative.rfind('/');
        const bool local_reference = slash == std::string::npos;
        const auto local = local_reference ? relative : relative.substr(slash + 1);
        const auto owner = local_reference ? scope : SubsystemObjectAddress(scope, relative.substr(0, slash));
        const auto model = models.find(owner);
        const auto resolved = model == models.end()
                                  ? std::nullopt : cfg::ResolveFrameDeclaration(*model->second, local);
        const bool intrinsic = resolved && resolved->is_origin && !resolved->body;
        if (!resolved || !resolved->Allows(use) ||
            (!local_reference && (intrinsic || !cfg::AllowsDescendantFrames(use)))) {
            const auto reason = resolved ? cfg::FrameReferenceError(use, relative)
                                         : "refers to undeclared object '" + relative + "'";
            throw cfg::internal::RecordValidationError(
                field.record_type, field.record_name, "'" + field.record_name + "' " +
                    field.field_name + " " + reason, field.field_name);
        }
        return intrinsic ? local : SubsystemObjectAddress(scope, relative);
    }

    bool SingleCoordinateJoint(const std::string& scope, const std::string& relative) const {
        const auto slash = relative.rfind('/');
        const auto owner = slash == relative.npos
                               ? scope : SubsystemObjectAddress(scope, relative.substr(0, slash));
        const auto found = models.find(owner);
        const auto local = slash == relative.npos ? relative : relative.substr(slash + 1);
        return found != models.end() &&
               cfg::internal::HasSingleCoordinateJoint(*found->second, local);
    }

    void Declare(const SubsystemDefinition& definition, const std::string& scope) {
        const auto declare = [&](const auto& records, ObjectNames& names, auto member) {
            for (const auto& record : records)
                names.Declare(SubsystemObjectAddress(scope, record.*member));
        };
        const auto& mechanics = definition.vehicle_definition;
        models.emplace(scope, &mechanics);
        const auto declare_frames = [&](const auto& records) {
            for (const auto& record : records) {
                const auto address = SubsystemObjectAddress(scope, record.name);
                if (auto error = cfg::FrameNameError(record.name))
                    throw cfg::internal::RecordValidationError(typeid(record), address,
                        "'" + address + "' name: " + std::string(*error), "name");
                frames.Declare(address);
            }
        };
        declare_frames(mechanics.rigid_bodies);
        declare_frames(mechanics.fixed_frames);
        declare_frames(mechanics.angle_driven_frames);
        for (const auto& frame : mechanics.angle_driven_frames) {
            angle_channels.Declare(LocalObjectAddress(scope, frame.angle_channel_name,
                {typeid(frame), SubsystemObjectAddress(scope, frame.name), "angle_channel_name"}), true);
        }
        const auto declare_family = [&](const auto& records, ObjectNames& names) {
            using Record = typename std::remove_cvref_t<decltype(records)>::value_type;
            declare(records, names, &Record::name);
        };
        VisitMechanicalJointFamilies(
            [&](auto member) { declare_family(mechanics.*member, joints); });
        // Constraints share the joint name space.
        declare_family(mechanics.frame_pair_constraints, joints);
        declare_family(mechanics.distance_constraints, joints);
        declare_family(mechanics.coordinate_couplings, joints);
        VisitMechanicalForceFamilies([&](auto member) {
            declare_family(mechanics.force_elements.*member, forces);
        });
        declare_family(mechanics.tyre_road_contacts, tyres);
        if (const auto& contact = definition.wheel_rail_contact_declaration) {
            declare(contact->carriers, carriers,
                    &cfg::VehicleContactCarrierDeclaration::carrier_name);
            declare(contact->interfaces, interfaces,
                    &cfg::VehicleContactInterfaceDeclaration::interface_name);
        }
    }
};

struct ScopedDefinition {
    std::string path;
    const SubsystemDefinition& model;
};

void CollectDefinitions(const SubsystemDefinition& model, const std::string& path,
                        AssemblyNames& names, std::vector<ScopedDefinition>& ordered) {
    names.Declare(model, path);
    ordered.push_back({path, model});
    for (const auto& instance : model.subsystems)
        CollectDefinitions(instance.model, SubsystemObjectAddress(path, instance.name), names,
                           ordered);
}

// Only parent-owned forces and constraints with descendant endpoints move to the final
// connection list.
// Other records keep their declaration order within each block.
bool ResolveMechanics(cfg::VehicleDefinition& mechanics, cfg::VehicleDefinition& connections,
                      const AssemblyNames& names, const std::string& path) {
    bool has_records = !mechanics.rigid_bodies.empty() || !mechanics.fixed_frames.empty() ||
                       !mechanics.angle_driven_frames.empty() || !mechanics.active_torque_couples.empty() ||
                       !mechanics.tyre_road_contacts.empty();
    for (auto& body : mechanics.rigid_bodies)
        body.name = SubsystemObjectAddress(path, body.name);
    for (auto& frame : mechanics.fixed_frames) {
        frame.name = SubsystemObjectAddress(path, frame.name);
        frame.body_name = names.Frame(path, frame.body_name, {typeid(frame), frame.name, "body_name"},
                                      cfg::FrameUse::kMarkerOwner);
    }
    for (auto& frame : mechanics.angle_driven_frames) {
        frame.name = SubsystemObjectAddress(path, frame.name);
        frame.parent_frame_name = names.Frame(path, frame.parent_frame_name,
            {typeid(frame), frame.name, "parent_frame_name"}, cfg::FrameUse::kMarkerOwner);
        frame.angle_channel_name = SubsystemObjectAddress(path, frame.angle_channel_name);
    }
    for (auto& tyre : mechanics.tyre_road_contacts) {
        tyre.name = LocalObjectAddress(path, tyre.name,
            {typeid(tyre), SubsystemObjectAddress(path, tyre.name), "name"});
        tyre.wheel_body_name = names.Frame(path, tyre.wheel_body_name,
            {typeid(tyre), tyre.name, "wheel_body_name"}, cfg::FrameUse::kBodyOrigin);
    }
    for (auto& couple : mechanics.active_torque_couples) {
        couple.channel_name = LocalObjectAddress(path, couple.channel_name,
            {typeid(couple), SubsystemObjectAddress(path, couple.channel_name), "channel_name"});
        const auto body = [&](const std::string& name, const char* field) {
            return names.Frame(path, name, {typeid(couple), couple.channel_name, field},
                               cfg::FrameUse::kBodyOrigin);
        };
        couple.axis_provider_body_name = body(couple.axis_provider_body_name, "axis_provider_body_name");
        couple.driven_body_name = body(couple.driven_body_name, "driven_body_name");
        couple.reaction_body_name = body(couple.reaction_body_name, "reaction_body_name");
    }
    VisitMechanicalJointFamilies([&](auto family) {
        for (auto& joint : mechanics.*family) {
            has_records = true;
            joint.name = SubsystemObjectAddress(path, joint.name);
            joint.parent_frame_name = names.Frame(path, joint.parent_frame_name,
                {typeid(joint), joint.name, "parent_frame_name"}, cfg::FrameUse::kJointParent);
            joint.child_frame_name = names.Frame(path, joint.child_frame_name,
                {typeid(joint), joint.name, "child_frame_name"}, cfg::FrameUse::kJointChild);
        }
    });
    VisitMechanicalForceFamilies([&](auto family) {
        for (auto& force : std::exchange(mechanics.force_elements.*family, {})) {
            const bool connects_descendants =
                force.reference_frame_name.contains('/') || force.opposite_frame_name.contains('/');
            force.name = SubsystemObjectAddress(path, force.name);
            force.reference_frame_name = names.Frame(path, force.reference_frame_name,
                {typeid(force), force.name, "reference_frame_name"}, cfg::FrameUse::kForceEnd);
            force.opposite_frame_name = names.Frame(path, force.opposite_frame_name,
                {typeid(force), force.name, "opposite_frame_name"}, cfg::FrameUse::kForceEnd);
            if (connects_descendants) {
                (connections.force_elements.*family).push_back(std::move(force));
            } else {
                has_records = true;
                (mechanics.force_elements.*family).push_back(std::move(force));
            }
        }
    });
    if (!mechanics.HasConstraints()) return has_records;
    // Source orders are local to an instance. Append its connections in that order, with
    // consecutive numbers in the shared list so they cannot interleave with earlier instances.
    cfg::VehicleDefinition local;
    std::size_t next_connection = connections.frame_pair_constraints.size() +
                                  connections.distance_constraints.size() +
                                  connections.coordinate_couplings.size();
    cfg::VisitConstraintsInOrder(mechanics, [&]<class Record>(Record constraint) {
        constraint.name = SubsystemObjectAddress(path, constraint.name);
        bool connects_descendants = false;
        if constexpr (std::same_as<Record, cfg::VehicleCoordinateCouplingDefinition>) {
            // Connections leave this block before its declaration is checked. Resolve each
            // joint against the original definition, including any terms local to this block.
            connects_descendants = std::ranges::any_of(constraint.terms, [](const auto& term) {
                return term.joint_name.contains('/');
            });
            if (connects_descendants) {
                cfg::internal::RequireCoordinateCoupling(
                    constraint, "'" + constraint.name + "'", [&](const auto& relative) {
                        return names.SingleCoordinateJoint(path, relative);
                    });
            }
            for (auto& term : constraint.terms)
                term.joint_name = SubsystemObjectAddress(path, term.joint_name);
        } else {
            const auto end = [&](const std::string& frame, const char* field) {
                connects_descendants |= frame.contains('/');
                return names.Frame(path, frame, {typeid(constraint), constraint.name, field},
                                   cfg::FrameUse::kConstraintEnd);
            };
            constraint.first_frame_name = end(constraint.first_frame_name, "first_frame_name");
            constraint.second_frame_name = end(constraint.second_frame_name, "second_frame_name");
        }
        auto& destination = connects_descendants ? connections : local;
        if (connects_descendants)
            constraint.constraint_order = next_connection++;
        else
            has_records = true;
        if constexpr (std::same_as<Record, cfg::VehicleCoordinateCouplingDefinition>)
            destination.coordinate_couplings.push_back(std::move(constraint));
        else if constexpr (std::same_as<Record, cfg::VehicleDistanceConstraintDefinition>)
            destination.distance_constraints.push_back(std::move(constraint));
        else
            destination.frame_pair_constraints.push_back(std::move(constraint));
    });
    mechanics.frame_pair_constraints = std::move(local.frame_pair_constraints);
    mechanics.distance_constraints = std::move(local.distance_constraints);
    mechanics.coordinate_couplings = std::move(local.coordinate_couplings);
    return has_records;
}

void ResolveContact(cfg::MechanicalAssemblyBlock& block, const AssemblyNames& names) {
    const auto& path = block.instance_path;
    auto& stations =
        block.mechanics.mechanical_track_station_layout.wheel_pair_station_reference_body_names;
    if (!block.contact) {
        for (auto& name : stations)
            name = names.Frame(path, name,
                {typeid(block.mechanics), path, "wheel_pair_station_reference_body_names"},
                cfg::FrameUse::kBodyOrigin);
        return;
    }
    for (auto& carrier : block.contact->carriers) {
        carrier.carrier_name = SubsystemObjectAddress(path, carrier.carrier_name);
        carrier.body_name = names.Frame(path, carrier.body_name,
            {typeid(carrier), carrier.carrier_name, "body_name"}, cfg::FrameUse::kBodyOrigin);
    }
    for (auto& interface : block.contact->interfaces) {
        interface.interface_name = SubsystemObjectAddress(path, interface.interface_name);
        interface.carrier_name = names.carriers.Resolve(path, interface.carrier_name,
                                                        {typeid(interface), interface.interface_name, "carrier_name"});
        interface.wheel_body_name = names.Frame(path, interface.wheel_body_name,
            {typeid(interface), interface.interface_name, "wheel_body_name"}, cfg::FrameUse::kBodyOrigin);
        if (auto& joint = interface.independent_wheel_revolute_joint_name)
            *joint = names.joints.Resolve(path, *joint, {typeid(interface), interface.interface_name, "independent_wheel_revolute_joint_name"});
    }
    stations = cfg::CollectWheelPairStationReferenceBodyNames(*block.contact);
}

void ResolveInitialState(ProjectInitialState& state, cfg::MechanicalAssemblyBlock& block,
                         const AssemblyNames& names) {
    block.uses_track_coordinates = state.reference_frame == InitialStateReferenceFrame::kTrack;
    for (const auto& body : state.free_bodies) {
        names.frames.RequireLocalInitial(block.instance_path, body.body_name, typeid(body));
        if (block.uses_track_coordinates) {
            block.free_bodies.emplace_back(body.TrackStartupState());
        } else {
            block.free_bodies.emplace_back(cfg::WorldBodyInitialState{
                {body.body_name, body.position_meters, body.rotation_reference_from_body},
                body.body_origin_velocity_in_inertial_expressed_in_reference_frame_meters_per_second,
                body.body_angular_velocity_in_inertial_expressed_in_body_frame_radians_per_second});
        }
    }
    const auto take = [&](auto& records, const ObjectNames& objects, auto key) {
        for (const auto& record : records)
            objects.RequireLocalInitial(block.instance_path, record.*key, typeid(record));
        return std::move(records);
    };
    block.revolute_joints =
        take(state.revolute_joints, names.joints, &cfg::RevoluteJointStartupState::joint_name);
    block.ball_rpy_joints =
        take(state.ball_rpy_joints, names.joints, &cfg::BallRpyJointStartupState::joint_name);
    block.prismatic_joints =
        take(state.prismatic_joints, names.joints, &cfg::PrismaticJointInitialState::joint_name);
    block.tyre_lateral_forces =
        take(state.tyre_lateral_forces, names.tyres, &cfg::TyreLateralForceInitialState::tyre_name);
    block.series_spring_viscous_dampers =
        take(state.series_spring_viscous_dampers, names.forces,
             &cfg::SeriesSpringViscousDamperForceState::element_name);
    block.point_to_point_series_spring_bilinear_dampers =
        take(state.point_to_point_series_spring_bilinear_dampers, names.forces,
             &cfg::PointToPointSeriesSpringBilinearDamperForceState::element_name);
    block.translational_spring_dampers =
        take(state.translational_spring_dampers, names.forces,
             &cfg::TranslationalSpringDamperNominalForce::element_name);
    block.point_to_point_hysteretic_springs =
        take(state.point_to_point_hysteretic_springs, names.forces,
             &cfg::PointToPointHystereticSpringNominalForce::element_name);
    std::span<const cfg::VehicleContactCarrierDeclaration> carriers;
    if (block.contact)
        carriers = block.contact->carriers;
    for (const auto& target : state.contact_carriers) {
        const auto carrier = std::ranges::find(
            carriers, target.carrier_name, &cfg::VehicleContactCarrierDeclaration::carrier_name);
        if (carrier == carriers.end())
            throw std::invalid_argument("initial support forces name undeclared carrier '" +
                                        target.carrier_name + "'");
        block.wheel_pair_target_support_forces.push_back({carrier->body_name,
                                                          target.left_support_force_newtons,
                                                          target.right_support_force_newtons});
    }
}

cfg::MechanicalAssemblyInput ResolveBlocks(const SubsystemDefinition& root_model,
                                          std::optional<std::vector<ResolvedSubsystemInitialState>> states) {
    cfg::MechanicalAssemblyInput input{};
    AssemblyNames names;
    std::vector<ScopedDefinition> ordered;
    CollectDefinitions(root_model, "", names, ordered);
    std::map<std::string, ProjectInitialState> states_by_path;
    if (states) {
        for (auto& [path, state] : *states)
            states_by_path.emplace(std::move(path), std::move(state));
    }
    for (const auto& [path, model] : ordered) {
        cfg::MechanicalAssemblyBlock block{};
        block.instance_path = path;
        block.mechanics = model.vehicle_definition;
        block.contact = model.wheel_rail_contact_declaration;
        const bool has_local_mechanics =
            ResolveMechanics(block.mechanics, input.connections, names, path);
        ResolveContact(block, names);
        if (model.visual_definition) {
            VisitVisualPartsInOrder(*model.visual_definition, [&](const auto& part) {
                names.Frame(path, part.body_name, {typeid(part), SubsystemObjectAddress(path, part.name),
                                                   "body_name"}, cfg::FrameUse::kBodyOrigin);
            });
        }
        // Parent connections have been resolved against the entire tree. The remaining
        // declaration, including its identifiers, follows the same rules as a single model.
        if (!root_model.subsystems.empty())
            internal::RequireMechanicalDeclaration(
                block.mechanics, block.contact ? &*block.contact : nullptr, path);
        if (states) {
            auto& initial = states_by_path[path];
            internal::RequireSubsystemInvariants(model, path, initial);
            ResolveInitialState(initial, block, names);
        }
        if (has_local_mechanics || block.contact || !block.series_spring_viscous_dampers.empty() ||
            !block.point_to_point_series_spring_bilinear_dampers.empty() ||
            !block.translational_spring_dampers.empty() ||
            !block.point_to_point_hysteretic_springs.empty())
            input.blocks.push_back(std::move(block));
    }
    return input;
}

}  // namespace

void internal::RequireMechanicalDeclaration(const cfg::VehicleDefinition& vehicle,
                                          const cfg::VehicleContactDeclaration* contact,
                                          const std::string& instance_path) {
    const auto path = SubsystemObjectAddress(instance_path, "$.model.vehicle_definition");
    try {
        cfg::internal::RequireVehicleDefinitionDeclarationInvariants(vehicle, path);
    } catch (const cfg::internal::StationReferenceError& error) {
        if (contact) {
            const auto& carrier = contact->carriers.at(error.index);
            throw cfg::internal::RecordValidationError(typeid(carrier), carrier.carrier_name,
                                                       error.what(), "body_name");
        }
        throw;
    }
}

void internal::ThrowProjectForceRefusal(const configuration::MechanicalAssemblyInput& input,
                                        const forces::ForceElementValidationError& error) {
    const auto locate = [&](const cfg::VehicleDefinition& definition) {
        VisitMechanicalForceFamilies([&](auto family) {
            for (const auto& force : definition.force_elements.*family) {
                if (cfg::SolverObjectName(force.name) == error.element_name)
                    throw cfg::internal::RecordValidationError(typeid(force), force.name, error.what());
            }
        });
    };
    for (const auto& block : input.blocks)
        locate(block.mechanics);
    locate(input.connections);
    throw error;
}

configuration::MechanicalAssemblyInput ResolveProjectAssemblyInput(
    const ProjectDocument& document,
    std::shared_ptr<const wheel_rail_contact::TrackIrregularityField> irregularity) {
    if (!document.run)
        throw std::invalid_argument("$.run: mechanical assembly requires root run settings");
    const auto& run = *document.run;
    auto input = ResolveBlocks(document.model, ResolveSubsystemInitialStates(document.model));
    input.gravitational_acceleration_meters_per_second_squared = run.gravitational_acceleration_meters_per_second_squared;
    if (run.track)
        input.track.emplace(run.track->geometry, run.track->cross_section, std::move(irregularity));
    // The contact meets the rail profile of the track; without a track there is none to meet.
    if (run.wheel_rail_contact && run.track)
        input.contact.emplace(run.wheel_rail_contact->wheel, run.wheel_rail_contact->computation,
                              run.track->cross_section.rail_profile.identifier());
    return input;
}

configuration::MechanicalAssemblyInput ResolveProjectAssemblyInput(
    const SubsystemDefinition& root_model, double gravity_meters_per_second_squared,
    std::optional<cfg::MechanicalAssemblyTrack> track,
    std::optional<cfg::MechanicalContactSettings> contact) {
    auto input = internal::ResolveInitializedModel(root_model);
    input.gravitational_acceleration_meters_per_second_squared = gravity_meters_per_second_squared;
    input.track = std::move(track);
    input.contact = std::move(contact);
    return input;
}

configuration::MechanicalAssemblyInput internal::ResolveInitializedModel(
    const SubsystemDefinition& model) {
    return ResolveBlocks(model, ResolveSubsystemInitialStates(model));
}

configuration::MechanicalAssemblyInput internal::ResolveProjectMechanicalDeclarations(
    const SubsystemDefinition& model, double gravity) {
    auto input = ResolveBlocks(model, {});
    input.gravitational_acceleration_meters_per_second_squared = gravity;
    return input;
}

}  // namespace orvd::vehicle_project
