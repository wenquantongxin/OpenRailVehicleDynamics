# Solves for start-up quantities that an assembly otherwise takes as given:
# the nominal forces and wheel supports that hold a vehicle at rest in a stated
# pose, the pose in which it comes to rest by itself, and the state in which a rail
# vehicle starts to run.

add_library(orvd_equilibrium STATIC
    src/rolling_motion.cc
    src/solve_preload.cc
    src/solve_static_equilibrium.cc
    src/solve_straight_running_start.cc
    src/steady_state.cc
    src/vehicle_at_rest.cc
    src/wheels.cc)
orvd_configure_first_party_target(orvd_equilibrium)
target_include_directories(orvd_equilibrium
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>)
target_link_libraries(orvd_equilibrium PUBLIC orvd_configuration)

set_target_properties(orvd_equilibrium PROPERTIES EXPORT_NAME equilibrium)
add_library(ORVD::equilibrium ALIAS orvd_equilibrium)
