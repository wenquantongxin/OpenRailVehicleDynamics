# Closes chains of bodies that the joints of a multibody model leave open: the
# equations of the constraints, the forces that uphold them, and what brings
# stated or drifted positions and velocities back to where they allow them.

add_library(orvd_multibody_constraints STATIC
    src/assemble_start.cc
    src/coordinate_coupling_equation.cc
    src/distance_equations.cc
    src/frame_pair_equations.cc
    src/independence.cc
    src/multibody_constraints.cc
    src/redundancy.cc)
orvd_configure_first_party_target(orvd_multibody_constraints)
target_include_directories(orvd_multibody_constraints
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>)
target_link_libraries(orvd_multibody_constraints PUBLIC orvd_multibody_model)

set_target_properties(orvd_multibody_constraints PROPERTIES
    EXPORT_NAME multibody_constraints)
add_library(ORVD::multibody_constraints ALIAS orvd_multibody_constraints)
