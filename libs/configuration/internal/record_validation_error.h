#pragma once

#include <cstddef>
#include <stdexcept>
#include <string>
#include <string_view>
#include <typeindex>

namespace orvd::configuration::internal {

// The source record of a refusal, with its field when the rule singles one out.
struct RecordValidationError : std::invalid_argument {
    RecordValidationError(std::type_index type, std::string_view name, const std::string& message,
                          std::string_view field = {})
        : std::invalid_argument(message), record_type(type), record_name(name), field_name(field) {}

    std::type_index record_type;
    std::string record_name;
    std::string field_name;
};

template <typename Operation>
decltype(auto) WithRecordLocation(std::type_index type, const std::string& name,
                                  Operation operation, std::string_view field = {}) {
    try {
        return operation();
    } catch (const std::invalid_argument& error) {
        throw RecordValidationError(type, name, error.what(), field);
    }
}

// A station list can repeat a body name. Its index identifies the offending entry.
struct StationReferenceError : std::invalid_argument {
    StationReferenceError(std::size_t index, const std::string& message)
        : std::invalid_argument(message), index(index) {}

    std::size_t index;
};

}  // namespace orvd::configuration::internal
