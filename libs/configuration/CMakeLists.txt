# Strict, one-shot loading of human-authored product configuration. JSON is an
# implementation detail: installed consumers receive typed ORVD objects and do
# not need the parser or its headers.

add_library(orvd_configuration STATIC
    src/assemble_mechanical_system.cc
    src/assemble_resolved_initial_context.cc
    src/assemble_vehicle_multibody_model.cc
    src/assembled_vehicle_system.cc
    src/configuration_identifier_validation.cc
    src/gz18_wheel_rail_contact.cc
    src/initial_positions.cc
    src/integration_state_families.cc
    src/irw_full_state_control_event_session.cc
    src/irw_full_state_control_observation_binding.cc
    src/irw_longitudinal_cruise_event_session.cc
    src/irw_wheel_rail_contact.cc
    src/load_irw_full_state_wheel_speed_guidance_controller.cc
    src/load_irw_longitudinal_cruise_controller.cc
    src/load_profile_points.cc
    src/load_resolved_startup_state.cc
    src/load_track_irregularity_field.cc
    src/import_delimited_track_irregularity.cc
    src/load_track_geometry.cc
    src/load_vehicle_contact_record.cc
    src/load_vehicle_definition.cc
    src/load_vtt_ea_mpc.cc
    src/load_vtt_straight_line_controller.cc
    src/load_wheel_drive_torque_command_conditioner.cc
    src/point_to_point_spring_definitions_json.cc
    src/point_to_point_spring_definition_validation.cc
    src/resolve_track_irregularity_field.cc
    src/resolved_startup_state_invariants.cc
    src/simulation_sample_clock.cc
    src/simulation_settings.cc
    src/simulation_settings_json.cc
    src/strict_json.cc
    src/track_cross_section.cc
    src/track_geometry_record.cc
    src/track_geometry_record_json_reading_and_writing.cc
    src/vehicle_contact_record.cc
    src/vehicle_contact_record_json_reading_and_writing.cc
    src/vehicle_contact_topology.cc
    src/vehicle_definition_invariants.cc
    src/vehicle_definition_inertia.cc
    src/vehicle_definition_json_reading_and_writing.cc
    src/vehicle_definition_validation.cc
    src/vtt_control_channel_order.cc
    src/vtt_straight_line_event_session.cc
    src/vtt_ea_mpc_event_session.cc
    src/wheel_rail_contact_personality_assembly.cc)

orvd_configure_first_party_target(orvd_configuration)

target_include_directories(orvd_configuration
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
    PRIVATE $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/internal>)

target_link_libraries(orvd_configuration
    PUBLIC orvd_actuation orvd_control orvd_forces orvd_integrators orvd_multibody_constraints
           orvd_multibody_model orvd_system_assembly orvd_track_geometry orvd_track_irregularity
           orvd_wheel_rail_contact
    PRIVATE $<BUILD_INTERFACE:nlohmann_json::nlohmann_json>)

set_target_properties(orvd_configuration PROPERTIES
    EXPORT_NAME configuration)
add_library(ORVD::configuration ALIAS orvd_configuration)
