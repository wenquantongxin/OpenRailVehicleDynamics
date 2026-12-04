# The document a graphical modelling tool edits for one rail vehicle: its
# mechanical definition, its wheel-rail contact record once provided, the
# gravity it is checked under, initial states, visual parts, and
# groups. It generates mechanical, contact and start-up records for assembly and persists
# the complete project. JSON stays inside: the public headers hold none, and the
# configuration library's encoders and strict parser are reached through its
# internal directory, which is not installed.

add_library(orvd_vehicle_project STATIC
    src/assemble_vehicle_project.cc
    src/generate_assembly_inputs_from_vehicle_project.cc
    src/make_vehicle_project_from_vehicle_definition.cc
    src/project_irregularity.cc
    src/resolve_project_assembly_input.cc
    src/subsystem_initial_values.cc
    src/visual_definition.cc
    src/visual_definition_json.cc
    src/vehicle_project_file_reading_and_writing.cc
    src/vehicle_project_files_in_directory.cc
    src/vehicle_project_initial_state.cc
    src/vehicle_project_invariants.cc
    src/vehicle_project_json_reading_and_writing.cc)

orvd_configure_first_party_target(orvd_vehicle_project)

target_include_directories(orvd_vehicle_project
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
    PRIVATE $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/internal>
            $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/libs/configuration/internal>)

target_link_libraries(orvd_vehicle_project
    PUBLIC orvd_configuration
    PRIVATE $<BUILD_INTERFACE:nlohmann_json::nlohmann_json>)

set_target_properties(orvd_vehicle_project PROPERTIES
    EXPORT_NAME vehicle_project)
add_library(ORVD::vehicle_project ALIAS orvd_vehicle_project)
