#pragma once

#include <cstddef>

namespace orvd::multibody_model {
enum class MechanicalCoordinateKind;
}

namespace orvd::system_assembly {
class SystemInstance;
}

namespace orvd::configuration {

// Mechanical counts are coordinate blocks, not entries of q or v.
// Each series force and tyre lateral force contributes one entry of z.
struct IntegrationStateFamilies {
    std::size_t translation{};
    std::size_t angle{};
    std::size_t quaternion{};
    std::size_t series_force{};
    std::size_t tyre_lateral_force{};

    [[nodiscard]] bool HasMechanicalCoordinates() const {
        return translation || angle || quaternion;
    }

    void AddCoordinateBlocks(multibody_model::MechanicalCoordinateKind kind, std::size_t count = 1);
    IntegrationStateFamilies& operator+=(const IntegrationStateFamilies& other);
    bool operator==(const IntegrationStateFamilies&) const = default;
};

[[nodiscard]] IntegrationStateFamilies DescribeIntegrationStates(const system_assembly::SystemInstance& system);

namespace state_family_names {
inline constexpr char kSeriesForce[] = "series_force";
inline constexpr char kTyreLateralForce[] = "tyre_lateral_force";
}  // namespace state_family_names

}  // namespace orvd::configuration
