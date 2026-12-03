# Internal long-window qualification tooling. Nothing in this directory is
# installed or exported; it consumes the product modules and never becomes one.

add_library(orvd_dynamics_qualification_support STATIC
    atomic_qualification_directory.cc
    gz18_qualification_runner.cc
    irw_passive_scenario_recipe_dispatch.cc
    irw_r300_aar5_v60_100hz_full_state_guidance_runner.cc
    qualification_continuous_state_writer.cc
    qualification_integration_configuration.cc
    qualification_integration_run.cc
    qualification_run_accounting.cc
    qualification_state_layout.cc
    station_series_projection.cc
    vehicle_qualification_runner.cc)

orvd_configure_first_party_target(orvd_dynamics_qualification_support)

if(NOT ORVD_STRICT_FLOATING_POINT_FLAG_AUDIT_PASSED)
    message(FATAL_ERROR
        "Dynamics qualification requires the strict floating-point flag audit")
endif()
if(NOT ORVD_STRICT_FLOATING_POINT_COMPILE_COMMAND_AUDIT_ENABLED)
    message(FATAL_ERROR
        "Dynamics qualification requires the final compile-command audit")
endif()

target_compile_definitions(orvd_dynamics_qualification_support PRIVATE
    ORVD_STRICT_FLOATING_POINT_FLAG_AUDIT_PASSED=1
    ORVD_QUALIFICATION_CXX_COMPILER_ID="${CMAKE_CXX_COMPILER_ID}"
    ORVD_QUALIFICATION_CXX_COMPILER_VERSION="${CMAKE_CXX_COMPILER_VERSION}"
    ORVD_QUALIFICATION_BUILD_TYPE="$<CONFIG>")

target_include_directories(orvd_dynamics_qualification_support
    PRIVATE ${PROJECT_SOURCE_DIR}/libs/configuration/internal
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}>)

target_link_libraries(orvd_dynamics_qualification_support
    PUBLIC orvd_configuration orvd_integrators orvd_scene_record nlohmann_json::nlohmann_json
    PRIVATE OpenMP::OpenMP_CXX)

add_executable(orvd_gz18_dynamics_qualification
    run_gz18_qualification.cc)
orvd_configure_first_party_target(orvd_gz18_dynamics_qualification)
target_link_libraries(orvd_gz18_dynamics_qualification
    PRIVATE orvd_dynamics_qualification_support)

add_executable(orvd_irw_passive_scenario
    run_irw_passive_scenario.cc)
orvd_configure_first_party_target(orvd_irw_passive_scenario)
target_link_libraries(orvd_irw_passive_scenario
    PRIVATE orvd_dynamics_qualification_support)

add_executable(orvd_irw_r300_aar5_v60_100hz_full_state_guidance
    run_irw_r300_aar5_v60_100hz_full_state_guidance.cc)
orvd_configure_first_party_target(
    orvd_irw_r300_aar5_v60_100hz_full_state_guidance)
target_link_libraries(orvd_irw_r300_aar5_v60_100hz_full_state_guidance
    PRIVATE orvd_dynamics_qualification_support)
