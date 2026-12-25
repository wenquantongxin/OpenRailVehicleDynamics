#include "passive_simulation_metadata.h"

#include <concepts>
#include <iomanip>
#include <limits>
#include <optional>
#include <variant>
#include <vector>

#include <nlohmann/json.hpp>

#include "orvd/configuration/simulation_sample_clock.h"
#include "orvd/forces/tyre_road_contact_force_plan.h"
#include "orvd/multibody_constraints/multibody_constraints.h"
#include "orvd/multibody_model/multibody_model.h"
#include "orvd/scene_observation/body_state.h"
#include "orvd/system_assembly/compiled_system_plan.h"
#include "orvd/vehicle_simulation/simulation_result_directory.h"
#include "orvd/vehicle_simulation/spring_observations.h"
#include "reaction_uniqueness.h"
#include "simulation_result_columns.h"

namespace orvd::vehicle_simulation {

nlohmann::json WorldBodyObservationContract(const std::vector<std::string>& names) {
    return {{"file", kObservationsFile},
            {"row_join_key", kObservationJoinKey},
            {"body_names", names},
            {"reference_frame", "world"},
            {"orientation", "world_from_body_wxyz"}};
}

namespace {

std::ofstream OpenSampleTable(const std::filesystem::path& path) {
    auto output = OpenSimulationResultFile(path);
    output << std::setprecision(std::numeric_limits<double>::max_digits10);
    WriteSampleColumns(output);
    return output;
}

class TyreTable {
 public:
    TyreTable(const std::filesystem::path& directory, const forces::TyreRoadContactForcePlan& plan)
        : plan_(plan), values_(plan.tyre_count()), output_(OpenSampleTable(directory / kTyreObservationsFile)) {
        output_ << '\t' << kElementNameColumn;
        WriteQuantityColumns(output_, kTyreColumns);
        output_ << '\n';
    }

    void Sample(std::size_t index, std::uint64_t nanoseconds, double seconds,
                const multibody_model::MultibodyEvaluationContext& context,
                const Eigen::Ref<const Eigen::VectorXd>& lateral_forces) {
        plan_.CalcObservations(context, lateral_forces, values_);
        for (int tyre = 0; tyre < plan_.tyre_count(); ++tyre) {
            const auto& value = values_[tyre];
            output_ << index << '\t' << nanoseconds << '\t' << seconds << '\t' << plan_.tyre_name(tyre)
                    << '\t' << value.normal_force_newtons << '\t' << value.longitudinal_force_newtons
                    << '\t' << value.longitudinal_slip << '\t' << value.sideslip_tangent
                    << '\t' << value.travel_angle_radians << '\t' << value.spin_radians_per_second << '\n';
        }
    }

    void Close() { output_.close(); }

 private:
    const forces::TyreRoadContactForcePlan& plan_;
    std::vector<forces::TyreRoadContactObservation> values_;
    std::ofstream output_;
};

}  // namespace

void ApplySampleHeldInputs(const system_assembly::SystemInstance& system,
                           system_assembly::SystemRuntimeContext& context,
                           const SampleHeldInputs& inputs, std::size_t sample) {
    if (!inputs) return;
    const auto& value = inputs(sample);
    system.SetHeldInputs(context, {
        .angles_radians = std::span(value.angles_radians.data(), value.angles_radians.size()),
        .torques_newton_metres = std::span(value.torques_newton_metres.data(), value.torques_newton_metres.size())});
}

MechanicalObservations WriteMechanicalObservations(
    const std::filesystem::path& directory, const system_assembly::SystemInstance& system,
    const system_assembly::CompiledSystemPlan& plan, const system_assembly::SystemRuntimeContext& accepted,
    const configuration::SimulationSampleClock& clock, std::span<const double> times,
    const Eigen::Ref<const Eigen::MatrixXd>& states, const PassiveContactObservationPlan* wheel_rail,
    const SampleHeldInputs& held_inputs_at_sample, const ContactDetailRequest* contact_detail) {
    std::optional<TyreTable> tyres;
    if (const auto* tyre_plan = system.tyre_road_contact_force_plan())
        tyres.emplace(directory, *tyre_plan);

    const auto& model = system.multibody_model();
    // Spatial constraints transmit a wrench just as joints do:
    // what the body of its first frame does to that of the second, about the origin of the second.
    const auto* constraints = system.constraints();
    std::ofstream reactions;
    if (model.num_joints() != 0 || constraints != nullptr) {
        reactions = OpenSampleTable(directory / kJointReactionsFile);
        reactions << '\t' << kElementNameColumn;
        WriteQuantityColumns(reactions, kJointReactionColumns);
        reactions << '\n';
    }
    std::ofstream uniqueness;
    if (constraints && constraints->allows_redundancy()) {
        uniqueness = OpenSampleTable(directory / kJointReactionUniquenessFile);
        uniqueness << '\t' << kElementNameColumn;
        WriteQuantityColumns(uniqueness, kJointReactionUniquenessColumns);
        uniqueness << '\n';
    }
    std::ofstream torques;
    std::ofstream forces;
    const auto sample_loads = [&](std::size_t index, std::uint64_t ns, double seconds,
                                  system_assembly::SystemRuntimeContext& context) {
        if (tyres) {
            const auto component = system.GetMultibodyComponentView(context, system.multibody_component());
            tyres->Sample(index, ns, seconds, component.context(), context.tyre_lateral_forces());
        }
        if (reactions.is_open()) {
            const auto tree = plan.CalcJointReactions(context);
            internal::ReactionUniqueness marks;
            if (uniqueness.is_open()) marks = internal::JudgeReactions(system, plan, context);
            std::size_t spatial_index = 0;
            const auto write = [&](std::string_view name, const Eigen::Vector3d& force,
                                   const Eigen::Vector3d& torque) {
                reactions << index << '\t' << ns << '\t' << seconds << '\t' << name;
                for (double value : force) reactions << '\t' << value;
                for (double value : torque) reactions << '\t' << value;
                reactions << '\n';
                if (uniqueness.is_open()) {
                    uniqueness << index << '\t' << ns << '\t' << seconds << '\t' << name;
                    for (bool unique : marks.spatial[spatial_index++]) uniqueness << '\t' << unique;
                    uniqueness << '\n';
                }
            };
            for (const auto& wrench : tree)
                write(model.GetJointName(wrench.joint), wrench.force_in_world_newtons,
                      wrench.torque_in_world_newton_metres);
            if (constraints != nullptr) {
                // The reactions of the joints have left the multipliers of this state behind.
                const auto component =
                    system.GetMultibodyComponentView(context, system.multibody_component());
                const auto& multipliers = component.constraint_workspace()->multipliers();
                for (const auto& reaction :
                     constraints->CalcReactions(component.context(), multipliers))
                    write(reaction.constraint_name, reaction.force_in_world_newtons,
                          reaction.torque_in_world_newton_metres);

                // Open only tables with terms of the matching kind.
                std::size_t term_index = 0;
                using Torque = multibody_model::AppliedRevoluteJointTorque;
                for (const auto& term : constraints->CalcCouplingLoads(multipliers)) {
                    const bool unique = !uniqueness.is_open() || marks.terms[term_index++];
                    const auto append = [&](std::ofstream& table, const char* file,
                                            std::span<const ResultColumn> columns,
                                            std::string_view joint, double value) {
                        if (!table.is_open()) {
                            table = OpenSampleTable(directory / file);
                            table << '\t' << kElementNameColumn << '\t' << kJointNameColumn;
                            WriteQuantityColumns(table, columns);
                            table << '\n';
                        }
                        table << index << '\t' << ns << '\t' << seconds << '\t'
                              << term.constraint_name << '\t' << joint << '\t' << value << '\t'
                              << unique << '\n';
                    };
                    std::visit([&]<typename Load>(const Load& load) {
                        const auto joint = model.GetJointName(load.joint);
                        if constexpr (std::same_as<Load, Torque>)
                            append(torques, kCouplingTorquesFile, kCouplingTorqueColumns,
                                   joint, load.torque_newton_metres);
                        else
                            append(forces, kCouplingForcesFile, kCouplingForceColumns,
                                   joint, load.force_newtons);
                    }, term.load);
                }
            }
        }
    };

    MechanicalObservations result;
    if (wheel_rail) {
        result.wheel_rail.emplace(wheel_rail->Replay(accepted, clock, times, states,
            [&](const VehicleContactSample& sample, system_assembly::SystemRuntimeContext& context) {
                sample_loads(sample.sample_index, sample.time_nanoseconds, sample.time_seconds, context);
            }, held_inputs_at_sample, contact_detail));
    } else {
        auto context = system.CreateDefaultRuntimeContext(0.0);
        system.CopyContextLocalData(accepted, *context);
        const auto component = system.GetMultibodyComponentView(*context, system.multibody_component());
        scene_observation::BodyStateSampler bodies(component.model());
        SpringObservationSamples springs(system.force_plan(), times.size());
        auto output = OpenSampleTable(directory / kObservationsFile);
        for (const auto& name : bodies.names())
            WriteQuantityColumns(output, kWorldBodyColumns, name);
        output << '\n';
        for (std::size_t i = 0; i < times.size(); ++i) {
            ApplySampleHeldInputs(system, *context, held_inputs_at_sample, i);
            system.SetTimeAndContinuousState(*context, times[i], states.col(static_cast<Eigen::Index>(i)));
            const auto ns = clock.TargetTimeNanoseconds(i);
            sample_loads(i, ns, times[i], *context);
            springs.Sample(i, ns, times[i], component.context(), context->nominal_forces());
            output << i << '\t' << ns << '\t' << times[i];
            for (const auto& body : bodies.Sample(component.context()))
                WriteWorldBodyState(output, body);
            output << '\n';
        }
        output.close();
        springs.WriteTables(directory);
        result.world_body_names = bodies.names();
    }
    if (tyres) tyres->Close();
    if (reactions.is_open()) reactions.close();
    if (uniqueness.is_open()) uniqueness.close();
    if (torques.is_open()) torques.close();
    if (forces.is_open()) forces.close();
    return result;
}

}  // namespace orvd::vehicle_simulation
