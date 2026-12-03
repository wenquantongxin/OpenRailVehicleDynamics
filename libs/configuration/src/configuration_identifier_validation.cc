#include "configuration_identifier_validation.h"

#include <format>
#include <stdexcept>
#include <string>

namespace orvd::configuration::internal {

void RequireConfigurationIdentifier(std::string_view identifier, std::string_view path,
                                    std::string_view what) {
    if (identifier.empty()) {
        throw std::invalid_argument(std::format("{} must be a non-empty {}", path, what));
    }
    for (const char character : identifier) {
        const bool admitted = (character >= 'A' && character <= 'Z') ||
                              (character >= 'a' && character <= 'z') ||
                              (character >= '0' && character <= '9') || character == '.' ||
                              character == '_' || character == '-';
        if (!admitted) {
            throw std::invalid_argument(std::format(
                "{} is a {} '{}' containing a character outside [A-Za-z0-9._-]; an "
                "identifier is a name, not a path or a sentence", path, what, identifier));
        }
    }
}

void RequireMatchingLogicalIdentifier(std::string_view actual, std::string_view expected,
                                      std::string_view field, std::string_view source) {
    RequireConfigurationIdentifier(actual, field, "logical identity");
    if (actual != expected) {
        throw std::invalid_argument(std::string(field) + " is '" + std::string(actual) +
                                    "', but the " + std::string(source) + " requires '" +
                                    std::string(expected) + "'");
    }
}

}  // namespace orvd::configuration::internal
