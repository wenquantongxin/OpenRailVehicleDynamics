#pragma once

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <vector>

#include "orvd/forces/vehicle_force_plan.h"

namespace orvd::vehicle_simulation {

// Sample vehicle force elements on the mechanical output clock.
// The force plan supplies the element names in the same order as the observations.
class SpringObservationSamples {
  public:
    SpringObservationSamples(const forces::VehicleForcePlan* plan, std::size_t sample_count);
    void Sample(std::size_t index, std::uint64_t nanoseconds, double seconds,
                const multibody_model::MultibodyEvaluationContext& context,
                const Eigen::Ref<const Eigen::VectorXd>& nominal_forces);
    void WriteTables(const std::filesystem::path& directory) const;

  private:
    struct SampleTime {
        std::uint64_t nanoseconds;
        double seconds;
    };
    const forces::VehicleForcePlan* plan_;
    std::vector<SampleTime> times_;
    std::vector<forces::PointToPointLinearSpringDamperObservation> linear_;
    std::vector<forces::PointToPointHystereticSpringObservation> hysteretic_;
    std::vector<forces::PointPlaneContactObservation> contacts_;
    std::vector<forces::RevoluteSpringDamperObservation> revolute_;
    std::vector<forces::PrescribedForceObservation> prescribed_;
};

}  // namespace orvd::vehicle_simulation
