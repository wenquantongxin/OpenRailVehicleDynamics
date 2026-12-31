#pragma once

#include <array>
#include <cstddef>
#include <span>
#include <vector>

#include "orvd/interpolation/natural_cubic_spline.h"
#include "orvd/wheel_rail_contact/profile_points.h"
#include "orvd/wheel_rail_contact/wheel_profile_preprocessing.h"
#include "orvd/wheel_rail_contact/wheel_rail_contact_solver.h"
#include "orvd/wheel_rail_contact/wheel_rail_pose.h"

namespace orvd::wheel_rail_contact {

struct ContactGeometryConfiguration {
    explicit ContactGeometryConfiguration(double rail_cant) : rail_cant_radians(rail_cant) {}

    // The wheel's nominal rolling radius: the radius at the profile's own
    // vertical datum, from which every local radius is an excursion.
    double nominal_rolling_radius_meters{0.42};
    // The lateral resolution at which the projected outline is collapsed into a
    // single-valued function. Not a sampling step — nothing is evaluated at a
    // bin's centre. It is the width within which two projected points are
    // treated as competing for the same lateral position, so that a fold in the
    // projection keeps only its outermost branch.
    double envelope_bin_width_meters{2.0e-5};
    // Zero keeps the authored rail nodes.
    double rail_profile_rescan_step_meters{0.0};
    // Nominal cant for the reported cross-section slope. The spatial
    // contact frame gets its cant from the placed rail profile.
    double rail_cant_radians;
};

// One contact patch: everything about its shape that a force law reads.
struct ContactPatch {
    // Inclination of the common normal relative to the wheel profile.
    double common_normal_angle_radians{0.0};
    // Profile slope before the rail frame places the section in space.
    double rail_profile_slope_angle_radians{0.0};
    // Nominal cross-section slope including the specified laying cant.
    double rail_slope_angle_radians{0.0};

    // Where the patch is, in the rail profile's lateral coordinate, and how
    // high the area centroid sits.
    double centroid_lateral_meters{0.0};
    double centroid_vertical_meters{0.0};

    // Where the patch is on the wheel's own profile, and the local rolling
    // radius there. The lateral coordinate carries no wheelset bias: it is
    // measured on the profile, and the distance out to the axle is the
    // consumer's to add.
    double wheel_station_meters{0.0};
    double wheel_longitudinal_meters{0.0};
    double rolling_radius_meters{0.0};

    // The deepest overlap, measured straight down the rail frame's vertical,
    // and the same depth turned onto the rail's surface normal.
    double vertical_penetration_meters{0.0};
    double normal_penetration_meters{0.0};

    // Span in y and width along the rail surface.
    double chord_width_meters{0.0};
    double arc_width_meters{0.0};
    double cross_section_area_square_meters{0.0};
    // Longitudinal chord at the deepest overlap.
    double longitudinal_length_meters{0.0};

    // The two surfaces' curvatures at the contact point. The wheel's is taken
    // on its own undeformed profile at the wheel station; the rail's is taken
    // in the rail frame at the centroid. They are deliberately not both in the
    // same frame.
    double wheel_curvature_per_meter{0.0};
    double rail_curvature_per_meter{0.0};

    // The point on the undeformed rail surface that this patch reduces about,
    // in the rail profile's own three coordinates. It is not the wheel point
    // and not a pressure centroid: it is where a rail material point is taken
    // to sit so that both bodies' velocities can be formed at one place.
    double rail_reference_longitudinal_meters{0.0};
    double rail_reference_lateral_meters{0.0};
    double rail_reference_vertical_meters{0.0};
};

struct ContactPatchSet {
    // Ascending in `centroid_lateral_meters`. A consumer that wants the patch
    // nearest the tread takes the one with the smallest normal angle, not the
    // first.
    std::array<ContactPatch, kMaxContactPatches> patches{};
    std::size_t count{0};
};

// A single projected wheel profile is fitted anew for each pose.
class ContactGeometryWorkspace {
  public:
    ContactGeometryWorkspace() = default;

  private:
    friend class ContactGeometrySolver;
    std::vector<std::array<double, 2>> projected_;
    std::vector<double> lateral_, vertical_;
    interpolation::NaturalCubicSplineWorkspace envelope_;
};

// Each connected interval of positive wheel height minus rail height is one
// contact patch. Both heights are measured downwards in the rail section.
class ContactGeometrySolver {
  public:
    // Builds the solver for one wheel of one wheelset against one rail.
    //
    // Both profiles are resolved for the given side here, so the caller hands
    // in the asset as authored. The wheel's preparation is applied at the same
    // time: whatever node set it lays is the node set every later evaluation of
    // the wheel surface uses.
    //
    // Throws std::invalid_argument when a profile has the wrong role, when
    // either has fewer than three points, or when a configuration number is not
    // usable.
    ContactGeometrySolver(const ProfilePoints& wheel_profile,
                          const ProfilePoints& rail_profile, WheelSide side,
                          const WheelProfilePreprocessingConfiguration& preparation,
                          const ContactGeometryConfiguration& configuration);

    // Once PrepareWorkspace has sized the workspace, no pose allocates.
    [[nodiscard]] ContactPatchSet Solve(const ContactPoseScalars& pose,
                                        ContactGeometryWorkspace& workspace) const;

    // Sizes a workspace for this solver without solving.
    void PrepareWorkspace(ContactGeometryWorkspace& workspace) const;

    [[nodiscard]] const ContactGeometryConfiguration& configuration() const & {
        return configuration_;
    }
    [[nodiscard]] const ContactGeometryConfiguration& configuration() const && =
        delete;
    [[nodiscard]] WheelSide side() const { return side_; }

    // The wheel node set the preparation laid, and the outline traced over it.
    // Exposed so that a caller can check the preparation against the same
    // observable the preprocessing layer publishes rather than infer it.
    [[nodiscard]] std::span<const double> wheel_node_lateral_meters() const & {
        return wheel_nodes_.lateral_meters;
    }
    [[nodiscard]] std::span<const double> wheel_node_lateral_meters() const && =
        delete;
    [[nodiscard]] std::span<const double> outline_height_meters() const & {
        return wheel_nodes_.vertical_meters;
    }
    [[nodiscard]] std::span<const double> outline_height_meters() const && = delete;
    [[nodiscard]] std::span<const double> outline_height_slope() const & {
        return wheel_nodes_.height_slope;
    }
    [[nodiscard]] std::span<const double> outline_height_slope() const && = delete;

  private:
    ContactGeometryConfiguration configuration_;
    WheelSide side_;
    bool smooth_outline_;
    WheelProfileControlNodes wheel_nodes_;
    interpolation::NaturalCubicSpline wheel_surface_;
    interpolation::NaturalCubicSpline rail_surface_;
};

}  // namespace orvd::wheel_rail_contact
