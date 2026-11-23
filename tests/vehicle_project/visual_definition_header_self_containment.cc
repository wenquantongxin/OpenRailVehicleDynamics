#include <filesystem>
#include <type_traits>
#include <utility>

#include "orvd/vehicle_project/visual_definition.h"

static_assert(std::is_same_v<decltype(orvd::vehicle_project::ReadVisualDefinitionFromFile(
                                 std::declval<const std::filesystem::path&>())),
                             orvd::vehicle_project::VisualDefinition>);
