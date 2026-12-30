add_library(orvd_coordinate_integrator_core_objects OBJECT
    src/newmark_core.cc
    src/zhai_core.cc)
orvd_configure_first_party_target(orvd_coordinate_integrator_core_objects)
target_include_directories(orvd_coordinate_integrator_core_objects
    PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(orvd_coordinate_integrator_core_objects
    PRIVATE Eigen3::Eigen)

add_library(orvd_integrators STATIC
    src/continuous_state_advancer.cc
    src/cvode_continuous_state_advancer.cc
    src/radau5_continuous_state_advancer.cc
    src/newmark_continuous_state_advancer.cc
    src/mechanical_integration_configuration.cc
    src/newmark_coordinate_layout.cc
    src/zhai_continuous_state_advancer.cc
    src/system_continuous_state_backend.cc
    src/system_derivative_batch.cc
    src/system_continuous_state_advancer.cc
    src/system_coordinate_problem.cc
    src/system_rhs_bridge.cc
    $<TARGET_OBJECTS:orvd_radau5_core_objects>
    $<TARGET_OBJECTS:orvd_coordinate_integrator_core_objects>)

orvd_configure_first_party_target(orvd_integrators)

target_include_directories(orvd_integrators
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
    PRIVATE
        ${PROJECT_SOURCE_DIR}/external/radau5/include
        ${PROJECT_SOURCE_DIR}/libs/multibody_runtime/internal)

target_link_libraries(orvd_integrators
    PUBLIC Eigen3::Eigen orvd_system_assembly)

# CVODE is an implementation dependency. No SUNDIALS type appears in a public
# ORVD header; static-library consumers receive only the link edge needed to
# resolve this object's private implementation.
target_link_libraries(orvd_integrators PRIVATE
    OpenMP::OpenMP_CXX
    SUNDIALS::cvode
    SUNDIALS::nvecserial
    SUNDIALS::sunmatrixdense
    SUNDIALS::sunlinsoldense)

set_target_properties(orvd_integrators PROPERTIES EXPORT_NAME integrators)
add_library(ORVD::integrators ALIAS orvd_integrators)
