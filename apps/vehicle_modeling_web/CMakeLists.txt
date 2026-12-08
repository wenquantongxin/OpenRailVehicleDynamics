add_subdirectory(modeling_service)
add_subdirectory(simulate_project)
add_subdirectory(read_simulation_results)

set(app_directory "${CMAKE_INSTALL_DATADIR}/OpenRailVehicleDynamics/vehicle_modeling_web")
install(FILES project_starting_point_catalogue.json DESTINATION "${app_directory}")
install(DIRECTORY project_templates DESTINATION "${app_directory}" FILES_MATCHING PATTERN "*.json")
