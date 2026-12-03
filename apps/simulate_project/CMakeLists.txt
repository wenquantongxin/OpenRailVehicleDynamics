add_executable(orvd_simulate_project simulate_vehicle_project.cc)
orvd_configure_first_party_target(orvd_simulate_project)
target_link_libraries(orvd_simulate_project PRIVATE
    orvd_vehicle_project_editing orvd_vehicle_simulation nlohmann_json::nlohmann_json)
# Installed products resolve co-installed libraries relative to the executable.
# A separate shared dependency prefix is selected by the runtime loader environment.
if(UNIX)
    file(RELATIVE_PATH library_from_bin "${CMAKE_INSTALL_FULL_BINDIR}" "${CMAKE_INSTALL_FULL_LIBDIR}")
    if(APPLE)
        set(loader_origin "@loader_path")
    else()
        set(loader_origin "$ORIGIN")
    endif()
    set(command_rpath "${loader_origin}/${library_from_bin}")
    list(APPEND command_rpath ${CMAKE_INSTALL_RPATH})
    set_target_properties(orvd_simulate_project PROPERTIES
        INSTALL_RPATH "${command_rpath}" INSTALL_RPATH_USE_LINK_PATH FALSE)
endif()
install(TARGETS orvd_simulate_project RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
