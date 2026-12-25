add_library(orvd_vehicle_simulation STATIC
    src/contact_observation_files.cc
    src/continuous_state_writer.cc
    src/failure_result_publication.cc
    src/integration_statistics_json.cc
    src/integration_timing.cc
    src/integration_work_accounting.cc
    src/passive_contact_observations.cc
    src/passive_simulation_archive.cc
    src/passive_simulation_metadata.cc
    src/playback_scene_sampling.cc
    src/reaction_uniqueness.cc
    src/result_table_index.cc
    src/simulation_failure_archive.cc
    src/simulation_result_curves.cc
    src/simulation_result_directory.cc
    src/simulation_state_layout.cc
    src/spring_observations.cc
    src/mechanical_observations.cc
    src/vehicle_integration.cc)

orvd_configure_first_party_target(orvd_vehicle_simulation)
target_include_directories(orvd_vehicle_simulation
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
    PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/internal)
target_link_libraries(orvd_vehicle_simulation
    PUBLIC orvd_configuration orvd_integrators orvd_scene_observation
    PRIVATE $<BUILD_INTERFACE:nlohmann_json::nlohmann_json>)

set_target_properties(orvd_vehicle_simulation PROPERTIES EXPORT_NAME vehicle_simulation)
add_library(ORVD::vehicle_simulation ALIAS orvd_vehicle_simulation)
