# CONTACT-rs as a wheel-rail contact solver, for ORVD's own research entries.
# Built on request only. Nothing here is installed or exported, and no product
# target links it.

add_library(orvd_contact_rs STATIC contact_rs_solver.cc contact_rs_field_tables.cc)
orvd_configure_first_party_target(orvd_contact_rs)
target_include_directories(orvd_contact_rs
    PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include
    PRIVATE ${PROJECT_SOURCE_DIR}/libs/configuration/internal)
target_link_libraries(orvd_contact_rs
    PUBLIC orvd_configuration
    PRIVATE ContactRs::contact_rs_c nlohmann_json::nlohmann_json)
