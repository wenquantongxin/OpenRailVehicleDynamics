#include "orvd/wheel_rail_contact/wheel_profile_preprocessing.h"

#include <type_traits>

namespace wr = orvd::wheel_rail_contact;
using LayNodes = wr::WheelProfileControlNodes (wr::WheelProfilePreprocessing::*)(
    const wr::ProfilePoints&, wr::WheelSide) const;

static_assert(std::is_same_v<decltype(&wr::WheelProfilePreprocessing::LayControlNodes), LayNodes>);
static_assert(std::is_same_v<decltype(&wr::WheelProfilePreprocessing::LayRailControlNodes),
                             LayNodes>);
