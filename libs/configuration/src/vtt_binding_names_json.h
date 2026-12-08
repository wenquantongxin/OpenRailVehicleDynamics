#pragma once

#include <array>
#include <stdexcept>
#include <string>

#include "strict_json.h"

namespace orvd::configuration::internal {

template<std::size_t N>
void ReadBindingNames(const strict_json::Json& binding, const char* field, std::array<std::string, N>& names) {
    const auto& value = binding.at(field);
    const std::string path = std::string("$.binding.") + field;
    strict_json::RequireArray(value, path);
    if (value.size() != N) {
        throw std::invalid_argument(path + " requires " + std::to_string(N) +
                                    " names, got " + std::to_string(value.size()));
    }
    for (std::size_t i = 0; i < N; ++i)
        names[i] = strict_json::RequireString(value[i], strict_json::ElementPath(path, i));
}

}  // namespace orvd::configuration::internal
