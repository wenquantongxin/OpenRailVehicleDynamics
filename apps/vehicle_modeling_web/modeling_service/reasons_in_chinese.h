#pragma once

#include <optional>
#include <string>
#include <string_view>

namespace orvd::vehicle_modeling_service {

// The Chinese of a reason that a library gives in English, its names and numbers as they stand.
// Nothing for a sentence the table does not have, and for one that could be read in more than one
// way: the English then stands alone.
[[nodiscard]] std::optional<std::string> ReasonInChinese(std::string_view reason);

}  // namespace orvd::vehicle_modeling_service
