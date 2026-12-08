#pragma once

#include <span>

#include "basic_mechanical_integration_configuration.h"
#include "orvd/multibody_model/multibody_model.h"

namespace orvd::integrators::internal {

// Validate before evaluating dynamics. Force scales apply only to force states.
void ValidateNewmarkConfiguration(const NewmarkConfiguration& configuration, int series_force_state_count);

// Expand Newton scales over the finalized model's coordinate blocks and the
// system's series-force range. The model outlives this view.
class NewmarkCoordinateLayout final {
   public:
    NewmarkCoordinateLayout(const multibody_model::MultibodyModel& model,
                            int series_force_state_size);

    [[nodiscard]] NewmarkCoreConfiguration Expand(
        const NewmarkConfiguration& configuration,
        const Eigen::Ref<const Eigen::VectorXd>& reference_q) const;

   private:
    int nq_;
    int nz_;
    std::span<const multibody_model::MechanicalCoordinateBlock> blocks_;
};

}  // namespace orvd::integrators::internal
