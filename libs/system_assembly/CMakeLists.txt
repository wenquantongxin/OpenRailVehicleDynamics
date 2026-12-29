# The model-neutral description and executable assembly layer.
#
# G40 starts with a compiled description library rather than an INTERFACE
# target: construction validates a finalized model, so there is real code whose
# behavior must be compiled and tested.  The public contract names the existing
# first-party modelling facade and no vendored type.

add_library(orvd_system_assembly STATIC
    src/compiled_system_plan.cc
    src/system_assembly_description.cc
    src/system_instance.cc
    src/system_runtime_context.cc)

orvd_configure_first_party_target(orvd_system_assembly)

target_include_directories(orvd_system_assembly
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
    PRIVATE ${PROJECT_SOURCE_DIR}/libs/multibody_runtime/internal)

target_link_libraries(orvd_system_assembly
    PUBLIC orvd_forces orvd_multibody_constraints orvd_multibody_model
    PRIVATE orvd_track_geometry OpenMP::OpenMP_CXX)

set_target_properties(orvd_system_assembly PROPERTIES
    EXPORT_NAME system_assembly)
add_library(ORVD::system_assembly ALIAS orvd_system_assembly)

# G46 exports this target as the model-neutral assembly layer.
