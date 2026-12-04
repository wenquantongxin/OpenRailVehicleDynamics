#include "vehicle_definition_inertia.h"

#include <cmath>
#include <string>

#include <Eigen/Eigenvalues>

#include "record_validation_error.h"

namespace orvd::configuration::internal {

void RequireValidRigidBodyInertia(const VehicleRigidBodyDefinition& body) {
    const auto error = [&](const char* field, const char* reason) {
        return RecordValidationError(typeid(body), body.name, "rigid body '" + body.name + "' " + reason,
                                     field);
    };
    if (!std::isfinite(body.mass_kilograms) || !(body.mass_kilograms > 0.0)) {
        throw error("mass_kilograms", "must have finite positive mass");
    }
    if (!body.moves_freely_in_world) {
        return;
    }
    const Eigen::Vector3d& moments =
        body.inertia_moments_about_center_of_mass_kilogram_square_meters;
    const Eigen::Vector3d& products =
        body.inertia_products_about_center_of_mass_kilogram_square_meters;
    Eigen::Matrix3d inertia;
    inertia << moments.x(), products.x(), products.y(), products.x(),
        moments.y(), products.z(), products.y(), products.z(), moments.z();

    if (inertia.allFinite()) {
        const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(inertia, Eigen::EigenvaluesOnly);
        if (solver.info() == Eigen::Success && solver.eigenvalues().minCoeff() > 0.0) {
            return;
        }
    }
    if (!moments.allFinite() || moments.minCoeff() <= 0.0) {
        throw error("inertia_moments_about_center_of_mass_kilogram_square_meters",
                    "must have finite positive moments of inertia about its centre of mass");
    }
    throw error("inertia_products_about_center_of_mass_kilogram_square_meters",
                products.allFinite() ? "has a centre-of-mass inertia tensor that is not positive definite"
                                     : "must have finite products of inertia about its centre of mass");
}

}  // namespace orvd::configuration::internal
