#include "orvd/vehicle_simulation/spring_observations.h"

#include <iomanip>
#include <span>

#include "orvd/vehicle_simulation/simulation_result_directory.h"
#include "simulation_result_columns.h"

namespace orvd::vehicle_simulation {

SpringObservationSamples::SpringObservationSamples(const forces::VehicleForcePlan* plan,
                                                   std::size_t sample_count)
    : plan_(plan),
      linear_(plan ? sample_count * plan->point_to_point_linear_spring_damper_count() : 0),
      hysteretic_(plan ? sample_count * plan->point_to_point_hysteretic_spring_count() : 0) {
    if (!linear_.empty() || !hysteretic_.empty()) times_.resize(sample_count);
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
}

void SpringObservationSamples::WriteTables(const std::filesystem::path& directory) const {
    const auto write = [&](const auto& values, const char* file, std::span<const ResultColumn> columns,
                           auto name, auto damping_force) {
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
                       << '\t' << (plan_->*name)(static_cast<int>(element))
                       << '\t' << value.length_meters << '\t' << value.length_rate_meters_per_second
                       << '\t' << value.spring_force_newtons << '\t' << (value.*damping_force)
                       << '\t' << value.force_newtons << '\n';
            }
        }
        output.close();
    };
    write(linear_, kLinearDampersFile, kLinearDamperColumns,
          &forces::VehicleForcePlan::point_to_point_linear_spring_damper_name,
          &forces::PointToPointLinearSpringDamperObservation::damping_force_newtons);
    write(hysteretic_, kHystereticSpringsFile, kHystereticSpringColumns,
          &forces::VehicleForcePlan::point_to_point_hysteretic_spring_name,
          &forces::PointToPointHystereticSpringObservation::hysteresis_force_newtons);
}

}  // namespace orvd::vehicle_simulation
