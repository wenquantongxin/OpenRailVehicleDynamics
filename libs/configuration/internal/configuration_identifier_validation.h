#pragma once

#include <string>
#include <string_view>

namespace orvd::configuration::internal {

void RequireConfigurationIdentifier(const std::string& identifier, const std::string& path,
                                    std::string_view what, bool quote_identifier = true);

void RequireMatchingLogicalIdentifier(std::string_view actual, std::string_view expected,
                                      std::string_view field, std::string_view source);

}  // namespace orvd::configuration::internal
