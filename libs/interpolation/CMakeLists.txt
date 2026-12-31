# Natural cubic interpolation of scalar samples and reusable storage for fitting.
# This layer depends only on the standard library and knows nothing about the
# physical meaning of the samples.

add_library(orvd_interpolation STATIC src/natural_cubic_spline.cc)

orvd_configure_first_party_target(orvd_interpolation)

target_include_directories(orvd_interpolation
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>)

set_target_properties(orvd_interpolation PROPERTIES EXPORT_NAME interpolation)
add_library(ORVD::interpolation ALIAS orvd_interpolation)
