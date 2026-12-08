add_library(orvd_tyre_road_contact STATIC src/fe253.cc)
orvd_configure_first_party_target(orvd_tyre_road_contact)

target_include_directories(orvd_tyre_road_contact
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>)
target_link_libraries(orvd_tyre_road_contact PUBLIC Eigen3::Eigen)

set_target_properties(orvd_tyre_road_contact PROPERTIES
    EXPORT_NAME tyre_road_contact)
add_library(ORVD::tyre_road_contact ALIAS orvd_tyre_road_contact)
