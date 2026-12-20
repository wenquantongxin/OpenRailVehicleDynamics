#include "orvd/wheel_rail_contact/wheel_rail_pose.h"

#include <type_traits>
#include <utility>

static_assert(std::is_same_v<
              decltype(orvd::wheel_rail_contact::BuildContactPoseScalars(
                  Eigen::Vector3d::Zero(), Eigen::Vector3d::UnitY(), 0.42)),
              orvd::wheel_rail_contact::ContactPoseScalars>);
