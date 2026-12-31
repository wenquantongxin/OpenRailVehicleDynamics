#include "orvd/vehicle_simulation/spring_observations.h"

#include <array>
#include <iomanip>
#include <span>

#include "orvd/vehicle_simulation/simulation_result_directory.h"
#include "simulation_result_columns.h"

namespace orvd::vehicle_simulation {

SpringObservationSamples::SpringObservationSamples(const forces::VehicleForcePlan* plan,
                                                   std::size_t sample_count)
    : plan_(plan),
      linear_(plan ? sample_count * plan->point_to_point_linear_spring_damper_count() : 0),
      hysteretic_(plan ? sample_count * plan->point_to_point_hysteretic_spring_count() : 0),
      contacts_(plan ? sample_count * plan->point_plane_contact_count() : 0),
      revolute_(plan ? sample_count * plan->revolute_spring_damper_count() : 0),
      prescribed_(plan ? sample_count * plan->prescribed_force_count() : 0) {
    if (!linear_.empty() || !hysteretic_.empty() || !contacts_.empty() ||
        !revolute_.empty() || !prescribed_.empty()) {
        times_.resize(sample_count);
    }
}

void SpringObservationSamples::Sample(std::size_t index, std::uint64_t nanoseconds, double seconds,
                                      const multibody_model::MultibodyEvaluationContext& context,
                                      const Eigen::Ref<const Eigen::VectorXd>& nominal_forces) {
    if (times_.empty()) return;
    times_[index] = {nanoseconds, seconds};
    if (!linear_.empty()) {
        const std::size_t count = plan_->point_to_point_linear_spring_damper_count();
        plan_->CalcPointToPointLinearSpringDamperObservations(
            context, std::span(linear_).subspan(index * count, count));
    }
    if (!hysteretic_.empty()) {
        const std::size_t count = plan_->point_to_point_hysteretic_spring_count();
        plan_->CalcPointToPointHystereticSpringObservations(
            context, nominal_forces, std::span(hysteretic_).subspan(index * count, count));
    }
    if (!contacts_.empty()) {
        const std::size_t count = plan_->point_plane_contact_count();
        plan_->CalcPointPlaneContactObservations(
            context, std::span(contacts_).subspan(index * count, count));
    }
    if (!revolute_.empty()) {
        const std::size_t count = plan_->revolute_spring_damper_count();
        plan_->CalcRevoluteSpringDamperObservations(
            seconds, context, std::span(revolute_).subspan(index * count, count));
    }
    if (!prescribed_.empty()) {
        const std::size_t count = plan_->prescribed_force_count();
        plan_->CalcPrescribedForceObservations(
            seconds, context, std::span(prescribed_).subspan(index * count, count));
    }
}

void SpringObservationSamples::WriteTables(const std::filesystem::path& directory) const {
    const auto write = [&](const auto& values, const char* file, std::span<const ResultColumn> columns,
                           auto name, auto row) {
        if (values.empty()) return;
        auto output = OpenSimulationResultFile(directory / file);
        output << std::setprecision(17);
        WriteSampleColumns(output);
        output << '\t' << kElementNameColumn;
        WriteQuantityColumns(output, columns);
        output << '\n';
        const std::size_t count = values.size() / times_.size();
        for (std::size_t sample = 0; sample < times_.size(); ++sample) {
            for (std::size_t element = 0; element < count; ++element) {
                const auto& value = values[sample * count + element];
                output << sample << '\t' << times_[sample].nanoseconds << '\t' << times_[sample].seconds
                       << '\t' << (plan_->*name)(static_cast<int>(element));
                for (double quantity : row(value)) output << '\t' << quantity;
                output << '\n';
            }
        }
        output.close();
    };
    const auto spring_row = [](auto damping_force) {
        return [damping_force](const auto& value) {
            return std::array{value.length_meters, value.length_rate_meters_per_second,
                              value.spring_force_newtons, value.*damping_force,
                              value.force_newtons};
        };
    };
    write(linear_, kLinearDampersFile, kLinearDamperColumns,
          &forces::VehicleForcePlan::point_to_point_linear_spring_damper_name,
          spring_row(&forces::PointToPointLinearSpringDamperObservation::damping_force_newtons));
    write(hysteretic_, kHystereticSpringsFile, kHystereticSpringColumns,
          &forces::VehicleForcePlan::point_to_point_hysteretic_spring_name,
          spring_row(&forces::PointToPointHystereticSpringObservation::hysteresis_force_newtons));
    write(contacts_, kPointPlaneContactsFile, kPointPlaneContactColumns,
          &forces::VehicleForcePlan::point_plane_contact_name, [](const auto& contact) {
              const auto& force = contact.force_on_point_in_world_newtons;
              return std::array{contact.penetration_meters,
                                contact.penetration_rate_meters_per_second,
                                contact.slip_speed_meters_per_second,
                                contact.normal_force_newtons,
                                contact.tangential_force_newtons,
                                force.x(), force.y(), force.z()};
          });
    write(revolute_, kRevoluteSpringDampersFile, kRevoluteSpringDamperColumns,
          &forces::VehicleForcePlan::revolute_spring_damper_name,
          [](const auto& load) { return std::array{load.torque_newton_metres}; });
    if (!revolute_.empty() && plan_->has_revolute_spring_damper_curves()) {
        write(revolute_, kRevoluteSpringDamperCommandsFile, kRevoluteSpringDamperCommandColumns,
              &forces::VehicleForcePlan::revolute_spring_damper_name, [](const auto& load) {
                  return std::array{load.nominal_angle_radians,
                                    load.nominal_angular_velocity_radians_per_second,
                                    load.additional_torque_newton_metres};
              });
    }
    write(prescribed_, kPrescribedForcesFile, kPrescribedForceColumns,
          &forces::VehicleForcePlan::prescribed_force_name, [](const auto& load) {
              const auto& force = load.force_on_opposite_in_world_newtons;
              const auto& point = load.application_point_in_world_meters;
              return std::array{load.applied_force_newtons, force.x(), force.y(), force.z(),
                                point.x(), point.y(), point.z()};
          });
}

}  // namespace orvd::vehicle_simulation
