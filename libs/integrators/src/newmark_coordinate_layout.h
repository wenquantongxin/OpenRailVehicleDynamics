#pragma once

#include <span>

#include "basic_mechanical_integration_configuration.h"
#include "orvd/multibody_model/multibody_model.h"

namespace orvd::integrators::internal {

// Validate before evaluating dynamics.
void ValidateNewmarkConfiguration(const NewmarkConfiguration& configuration, int nz);

// Expand Newton scales over the finalized model's coordinate blocks and
// append the internal-state scales in z order. The model outlives this view.
class NewmarkCoordinateLayout final {
   public:
    NewmarkCoordinateLayout(const multibody_model::MultibodyModel& model, int nz);

    [[nodiscard]] NewmarkCoreConfiguration Expand(
        const NewmarkConfiguration& configuration,
        const Eigen::Ref<const Eigen::VectorXd>& reference_q) const;

   private:
    int nq_;
    int nz_;
    std::span<const multibody_model::MechanicalCoordinateBlock> blocks_;
};

}  // namespace orvd::integrators::internal
