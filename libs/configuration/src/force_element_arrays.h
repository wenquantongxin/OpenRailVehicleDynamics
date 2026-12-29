#pragma once

#include <ranges>
#include <string>

#include "orvd/configuration/vehicle_definition.h"

namespace orvd::configuration::internal {

// Read, write and diagnose each family under the same array key.
template <class Record>
const std::string& ForceElementArrayKey() {
    static const std::string key = std::string(forces::kForceFamily<Record>.kind_word) + "s";
    return key;
}

void VisitForceElementArrays(auto& definitions, auto visit) {
    const auto visit_array = [&](auto& records) {
        using Record = std::ranges::range_value_t<decltype(records)>;
        visit(ForceElementArrayKey<Record>(), records);
    };
    forces::VisitForceElementFamilies(visit_array, definitions);
}

}  // namespace orvd::configuration::internal
