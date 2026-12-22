#include "orvd/contact_rs/contact_rs_field_tables.h"

#include <type_traits>

static_assert(std::is_constructible_v<orvd::contact_rs::ContactRsFieldTables,
                                      const std::filesystem::path&>);
