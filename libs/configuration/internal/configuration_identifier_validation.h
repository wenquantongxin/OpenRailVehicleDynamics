#pragma once

#include <string_view>

namespace orvd::configuration::internal {

void RequireConfigurationIdentifier(std::string_view identifier, std::string_view path,
                                    std::string_view what);

void RequireMatchingLogicalIdentifier(std::string_view actual, std::string_view expected,
                                      std::string_view field, std::string_view source);

}  // namespace orvd::configuration::internal
