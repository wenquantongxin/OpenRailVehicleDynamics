#include "configuration_identifier_validation.h"

#include <filesystem>
#include <stdexcept>

namespace orvd::configuration::internal {

void RequireConfigurationIdentifier(const std::string& identifier, const std::string& path,
                                    std::string_view what, bool quote_identifier) {
    if (identifier.empty()) {
        throw std::invalid_argument(path + " must be a non-empty " + std::string(what));
    }
    for (const char character : identifier) {
        const bool admitted = (character >= 'A' && character <= 'Z') ||
                              (character >= 'a' && character <= 'z') ||
                              (character >= '0' && character <= '9') || character == '.' ||
                              character == '_' || character == '-';
        if (!admitted) {
            const std::string quoted = quote_identifier ? " '" + identifier + "'" : "";
            throw std::invalid_argument(path + " is a " + std::string(what) + quoted +
                                        " containing a character outside [A-Za-z0-9._-]; an "
                                        "identifier is a name, not a path or a sentence");
        }
    }
}

void RequireMatchingLogicalIdentifier(std::string_view actual, std::string_view expected,
                                      std::string_view field, std::string_view source) {
    const bool path_like = actual.empty() || actual.find('/') != actual.npos ||
                           actual.find('\\') != actual.npos || actual.find("..") != actual.npos ||
                           actual.find("${") != actual.npos ||
                           std::filesystem::path(std::string(actual)).is_absolute();
    if (path_like) {
        throw std::invalid_argument(std::string(field) + " is '" + std::string(actual) +
                                    "', but this field is a logical identity and may "
                                    "not be an absolute path, contain a path "
                                    "separator, '..' or a variable expression");
    }
    if (actual != expected) {
        throw std::invalid_argument(std::string(field) + " is '" + std::string(actual) +
                                    "', but the " + std::string(source) + " requires '" +
                                    std::string(expected) + "'");
    }
}

}  // namespace orvd::configuration::internal
