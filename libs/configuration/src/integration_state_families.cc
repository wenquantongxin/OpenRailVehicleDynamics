#include "orvd/configuration/integration_state_families.h"

#include "orvd/multibody_model/multibody_model.h"
#include "orvd/system_assembly/system_instance.h"

namespace orvd::configuration {

void IntegrationStateFamilies::AddCoordinateBlocks(multibody_model::MechanicalCoordinateKind kind,
                                                    std::size_t count) {
    using enum multibody_model::MechanicalCoordinateFamily;
    switch (CoordinateFamilyOf(kind)) {
        case kTranslation: translation += count; break;
        case kAngle: angle += count; break;
        case kQuaternion: quaternion += count; break;
    }
}

IntegrationStateFamilies& IntegrationStateFamilies::operator+=(const IntegrationStateFamilies& other) {
    translation += other.translation;
    angle += other.angle;
    quaternion += other.quaternion;
    series_force += other.series_force;
    tyre_lateral_force += other.tyre_lateral_force;
    return *this;
}

IntegrationStateFamilies DescribeIntegrationStates(const system_assembly::SystemInstance& system) {
    IntegrationStateFamilies states;
    for (const auto& block : system.multibody_model().coordinate_blocks())
        states.AddCoordinateBlocks(block.kind);
    const auto& layout = system.internal_state_layout();
    states.series_force = layout.series_force.size;
    states.tyre_lateral_force = layout.tyre_lateral_force.size;
    return states;
}

}  // namespace orvd::configuration
