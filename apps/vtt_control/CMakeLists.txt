add_executable(orvd_simulate_vtt_ea simulate_vtt_ea.cc)
orvd_configure_first_party_target(orvd_simulate_vtt_ea)
target_link_libraries(orvd_simulate_vtt_ea PRIVATE
    orvd_vehicle_project orvd_vehicle_simulation nlohmann_json::nlohmann_json)

set(app_directory "${CMAKE_INSTALL_DATADIR}/OpenRailVehicleDynamics/vtt_control")
file(RELATIVE_PATH VTT_EA_COMMAND_FROM_APP
    "${CMAKE_INSTALL_FULL_DATADIR}/OpenRailVehicleDynamics/vtt_control"
    "${CMAKE_INSTALL_FULL_BINDIR}/orvd_simulate_vtt_ea${CMAKE_EXECUTABLE_SUFFIX}")
configure_file(vtt_control.py vtt_control.py @ONLY)
install(FILES "${CMAKE_CURRENT_BINARY_DIR}/vtt_control.py" vtt_metrics.py replay.html
    DESTINATION "${app_directory}")
install(FILES scenarios/04_continuous_obstacles.json DESTINATION "${app_directory}/scenarios")
install(DIRECTORY integration_configurations DESTINATION "${app_directory}" FILES_MATCHING PATTERN "*.json")
