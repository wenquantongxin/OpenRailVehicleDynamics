cmake_minimum_required(VERSION 3.24)

foreach(required_variable
        ORVD_BUILD_DIR
        ORVD_SOURCE_DIR
        PYTHON_EXECUTABLE
        INSTALLATION_SOURCE_DIR
        WORK_ROOT
        CMAKE_GENERATOR_NAME
        CMAKE_CXX_COMPILER_PATH
        BUILD_CONFIG
        EXECUTABLE_SUFFIX
        INSTALL_BINDIR
        INSTALL_LIBDIR
        INSTALL_DATADIR
        OPENMP_REFERENCE_CACHE)
    if(NOT DEFINED ${required_variable})
        message(FATAL_ERROR "${required_variable} was not given")
    endif()
endforeach()

if(NOT EXISTS "${OPENMP_REFERENCE_CACHE}")
    message(FATAL_ERROR
        "the parent build supplied no OpenMP reference cache")
endif()

function(run_checked label)
    message(STATUS "${label}")
    execute_process(
        COMMAND ${ARGN}
        RESULT_VARIABLE result
        OUTPUT_VARIABLE output
        ERROR_VARIABLE errors)
    if(NOT "${result}" STREQUAL "0")
        message(FATAL_ERROR
            "${label} failed with exit code ${result}:\n${output}${errors}")
    endif()
    message(STATUS "${label} passed")
    if(NOT "${output}${errors}" STREQUAL "")
        message("${output}${errors}")
    endif()
endfunction()

function(find_single_executable output_variable basename search_root)
    file(GLOB_RECURSE candidates LIST_DIRECTORIES FALSE
         "${search_root}/${basename}${EXECUTABLE_SUFFIX}")
    list(LENGTH candidates candidate_count)
    if(NOT candidate_count EQUAL 1)
        message(FATAL_ERROR
            "expected one '${basename}${EXECUTABLE_SUFFIX}' below "
            "'${search_root}', found ${candidate_count}: ${candidates}")
    endif()
    list(GET candidates 0 executable)
    set(${output_variable} "${executable}" PARENT_SCOPE)
endfunction()

function(run_installed_consumer basename)
    find_single_executable(executable "${basename}" "${consumer_build}")
    run_checked("running installed consumer ${basename}" "${executable}" ${ARGN})
    get_filename_component(runtime_directory "${executable}" DIRECTORY)
    # Preserve the list inside one -D argument across run_checked's function
    # boundary so the checker receives both the executable and toolchain dirs.
    string(REPLACE ";" "\\;" runtime_directories_argument
           "${runtime_directory};${toolchain_runtime_directory}")
    run_checked(
        "checking runtime dependencies of ${basename}"
        "${CMAKE_COMMAND}"
        "-DCHECKED_EXECUTABLE=${executable}"
        "-DRUNTIME_SEARCH_DIRECTORIES=${runtime_directories_argument}"
        -P "${INSTALLATION_SOURCE_DIR}/verify_runtime_dependencies.cmake")
endfunction()

if("${WORK_ROOT}" STREQUAL "${ORVD_BUILD_DIR}" OR
   "${WORK_ROOT}" STREQUAL "${ORVD_SOURCE_DIR}")
    message(FATAL_ERROR "WORK_ROOT must be dedicated installation-test storage")
endif()

file(REMOVE_RECURSE "${WORK_ROOT}")
file(MAKE_DIRECTORY "${WORK_ROOT}")
set(original_prefix "${WORK_ROOT}/stage-original")
set(relocated_prefix "${WORK_ROOT}/stage-relocated")
set(consumer_source "${WORK_ROOT}/consumer-source")
set(consumer_build "${WORK_ROOT}/consumer-build")

run_checked(
    "installing ORVD"
    "${CMAKE_COMMAND}" --install "${ORVD_BUILD_DIR}"
    --prefix "${original_prefix}" --config "${BUILD_CONFIG}")
if(NOT EXISTS "${original_prefix}")
    message(FATAL_ERROR "ORVD installation produced no prefix")
endif()
file(RENAME "${original_prefix}" "${relocated_prefix}")

set(installed_track_geometry_directory
    "${relocated_prefix}/${INSTALL_DATADIR}/OpenRailVehicleDynamics/track_library/geometries")
set(installed_track_geometry
    "${installed_track_geometry_directory}/straight_level_2000m.json")
set(installed_r300_track_geometry
    "${installed_track_geometry_directory}/r300_centerline_superelevation_1100m.json")
set(installed_chunshen_station_track_geometry
    "${installed_track_geometry_directory}/chunshen_station.json")
set(installed_additional_track_geometries
    "${installed_track_geometry_directory}/r600_centerline_superelevation_1100m.json"
    "${installed_track_geometry_directory}/r800_centerline_superelevation_1100m.json"
    "${installed_track_geometry_directory}/r1000_centerline_superelevation_300m.json"
    "${installed_track_geometry_directory}/straight_level_1100m.json")
if(NOT EXISTS "${installed_track_geometry}")
    message(FATAL_ERROR
        "the relocated prefix has no installed track geometry record")
endif()
if(NOT EXISTS "${installed_r300_track_geometry}")
    message(FATAL_ERROR
        "the relocated prefix has no installed R300 track geometry record")
endif()
if(NOT EXISTS "${installed_chunshen_station_track_geometry}")
    message(FATAL_ERROR
        "the relocated prefix has no installed Chunshen Station "
        "track geometry record")
endif()
foreach(installed_additional_track_geometry IN LISTS
        installed_additional_track_geometries)
    if(NOT EXISTS "${installed_additional_track_geometry}")
        message(FATAL_ERROR
            "the relocated prefix has no installed track geometry record "
            "'${installed_additional_track_geometry}'")
    endif()
endforeach()

set(installed_vehicle_definition
    "${relocated_prefix}/${INSTALL_DATADIR}/OpenRailVehicleDynamics/vehicle_library/gz18/vehicle_definition.json")
if(NOT EXISTS "${installed_vehicle_definition}")
    message(FATAL_ERROR
        "the relocated prefix has no installed vehicle definition record")
endif()
set(installed_irw_vehicle_definition
    "${relocated_prefix}/${INSTALL_DATADIR}/OpenRailVehicleDynamics/vehicle_library/irw/vehicle_definition.json")
if(NOT EXISTS "${installed_irw_vehicle_definition}")
    message(FATAL_ERROR
        "the relocated prefix has no installed IRW vehicle definition record")
endif()
set(installed_irw_startup_state
    "${relocated_prefix}/${INSTALL_DATADIR}/OpenRailVehicleDynamics/vehicle_library/irw/startup_states/moving_startup_60kmh.json")
if(NOT EXISTS "${installed_irw_startup_state}")
    message(FATAL_ERROR
        "the relocated prefix has no installed IRW H3 start-up record")
endif()
set(installed_irw_controller
    "${relocated_prefix}/${INSTALL_DATADIR}/OpenRailVehicleDynamics/controller_library/irw/irw_r300_v60_full_state_wheel_speed_guidance_controller.json")
if(NOT EXISTS "${installed_irw_controller}")
    message(FATAL_ERROR
        "the relocated prefix has no installed IRW full-state controller record")
endif()
set(installed_irw_cruise_controller
    "${relocated_prefix}/${INSTALL_DATADIR}/OpenRailVehicleDynamics/controller_library/irw/irw_v60_common_wheel_speed_cruise_controller.json")
if(NOT EXISTS "${installed_irw_cruise_controller}")
    message(FATAL_ERROR
        "the relocated prefix has no installed IRW longitudinal cruise "
        "controller record")
endif()

# The start-up state sits in a subdirectory of the vehicle library, so it is
# carried by the same recursive install rule. The consumer below loads it for
# real rather than this script only asserting the file arrived.
set(installed_startup_state
    "${relocated_prefix}/${INSTALL_DATADIR}/OpenRailVehicleDynamics/vehicle_library/gz18/startup_states/moving_startup_60kmh.json")
set(installed_data_root
    "${relocated_prefix}/${INSTALL_DATADIR}/OpenRailVehicleDynamics")
set(installed_wheel_profile
    "${installed_data_root}/vehicle_library/gz18/wheel_profiles/gz18_reference_wheel_profile.json")
set(installed_irw_wheel_profile
    "${installed_data_root}/vehicle_library/irw/wheel_profiles/irw_reference_wheel_profile.json")
set(installed_rail_profile
    "${installed_data_root}/track_library/rail_profiles/uic60_rail_profile.json")
set(installed_aar5_irregularity
    "${installed_data_root}/track_library/irregularities/aar5_irregularity.json")
set(installed_aar5_lateral_irregularity
    "${installed_data_root}/track_library/irregularities/series/aar5_lateral.json")
set(installed_aar5_vertical_irregularity
    "${installed_data_root}/track_library/irregularities/series/aar5_vertical.json")
set(installed_aar6_irregularity
    "${installed_data_root}/track_library/irregularities/aar6_irregularity.json")
set(installed_aar6_lateral_irregularity
    "${installed_data_root}/track_library/irregularities/series/aar6_lateral.json")
set(installed_aar6_vertical_irregularity
    "${installed_data_root}/track_library/irregularities/series/aar6_vertical.json")
set(installed_erri_low_irregularity
    "${installed_data_root}/track_library/irregularities/erri_low_irregularity.json")
set(installed_erri_low_lateral_irregularity
    "${installed_data_root}/track_library/irregularities/series/erri_low_lateral.json")
set(installed_erri_low_vertical_irregularity
    "${installed_data_root}/track_library/irregularities/series/erri_low_vertical.json")
foreach(installed_profile IN ITEMS
        "${installed_wheel_profile}" "${installed_irw_wheel_profile}"
        "${installed_rail_profile}")
    if(NOT EXISTS "${installed_profile}")
        message(FATAL_ERROR
            "the relocated prefix has no installed profile '${installed_profile}'")
    endif()
endforeach()
foreach(installed_irregularity IN ITEMS
        "${installed_aar5_irregularity}"
        "${installed_aar5_lateral_irregularity}"
        "${installed_aar5_vertical_irregularity}"
        "${installed_data_root}/track_library/irregularities/aar5_lateral_vertical_irregularity.json"
        "${installed_data_root}/track_library/irregularities/series/aar5_gauge.json"
        "${installed_data_root}/track_library/irregularities/series/aar5_roll.json"
        "${installed_aar6_irregularity}"
        "${installed_aar6_lateral_irregularity}"
        "${installed_aar6_vertical_irregularity}"
        "${installed_data_root}/track_library/irregularities/aar6_lateral_vertical_irregularity.json"
        "${installed_data_root}/track_library/irregularities/series/aar6_gauge.json"
        "${installed_data_root}/track_library/irregularities/series/aar6_roll.json"
        "${installed_erri_low_irregularity}"
        "${installed_erri_low_lateral_irregularity}"
        "${installed_erri_low_vertical_irregularity}")
    if(NOT EXISTS "${installed_irregularity}")
        message(FATAL_ERROR
            "the relocated prefix has no installed track-irregularity asset "
            "'${installed_irregularity}'")
    endif()
endforeach()
file(GLOB_RECURSE package_configs LIST_DIRECTORIES FALSE
     "${relocated_prefix}/*OpenRailVehicleDynamicsConfig.cmake")
list(LENGTH package_configs package_config_count)
if(NOT package_config_count EQUAL 1)
    message(FATAL_ERROR
        "the relocated prefix contains ${package_config_count} package config "
        "files instead of one: ${package_configs}")
endif()
list(GET package_configs 0 installed_package_config)
file(READ "${installed_package_config}" installed_package_config_text)
get_filename_component(installed_package_config_directory
                       "${installed_package_config}" DIRECTORY)
set(installed_platform_toolchain_module
    "${installed_package_config_directory}/OrvdPlatformToolchainBootstrap.cmake")
if(NOT EXISTS "${installed_platform_toolchain_module}")
    message(FATAL_ERROR
        "the installed package omitted its platform toolchain module")
endif()
string(FIND "${installed_package_config_text}"
       "OrvdPlatformToolchainBootstrap.cmake"
       platform_toolchain_include_position)
if(platform_toolchain_include_position EQUAL -1)
    message(FATAL_ERROR
        "the installed package does not load its platform toolchain module")
endif()
string(FIND "${installed_package_config_text}"
       "find_dependency(Eigen3 3.4.0 EXACT CONFIG)"
       exact_eigen_dependency_position)
if(exact_eigen_dependency_position EQUAL -1)
    message(FATAL_ERROR
        "the installed package does not preserve the exact Eigen dependency")
endif()
string(FIND "${installed_package_config_text}"
       "find_dependency(fmt 9.1.0 EXACT CONFIG NO_SYSTEM_ENVIRONMENT_PATH)"
       isolated_fmt_dependency_position)
if(isolated_fmt_dependency_position EQUAL -1)
    message(FATAL_ERROR
        "the installed package does not preserve and isolate the exact fmt "
        "dependency from PATH-provided toolchains")
endif()
string(FIND "${installed_package_config_text}"
       "find_dependency(OpenMP COMPONENTS CXX)"
       openmp_dependency_position)
if(openmp_dependency_position EQUAL -1)
    message(FATAL_ERROR
        "the installed package does not restore its OpenMP dependency")
endif()

# Relocation is a property of installed CMake metadata, not of debug strings in
# compiled archives.  Inspect only the files a future find_package() reads.
file(GLOB_RECURSE installed_cmake_files LIST_DIRECTORIES FALSE
     "${relocated_prefix}/*.cmake")
foreach(installed_cmake_file IN LISTS installed_cmake_files)
    file(READ "${installed_cmake_file}" installed_cmake_text)
    foreach(forbidden_text
            "${original_prefix}"
            "${ORVD_SOURCE_DIR}"
            "/opt/")
        if(NOT forbidden_text STREQUAL "")
            string(FIND "${installed_cmake_text}" "${forbidden_text}"
                   forbidden_position)
            if(NOT forbidden_position EQUAL -1)
                message(FATAL_ERROR
                    "installed package metadata '${installed_cmake_file}' "
                    "contains the forbidden path '${forbidden_text}'")
            endif()
        endif()
    endforeach()
endforeach()

file(COPY "${INSTALLATION_SOURCE_DIR}/consumer/"
     DESTINATION "${consumer_source}")

set(prefix_path "${relocated_prefix}")
if(DEFINED DEPENDENCY_PREFIX_PATH AND NOT DEPENDENCY_PREFIX_PATH STREQUAL "")
    list(APPEND prefix_path ${DEPENDENCY_PREFIX_PATH})
endif()
list(JOIN prefix_path ";" prefix_path_joined)
set(consumer_prefix_cache "${WORK_ROOT}/consumer-prefix-cache.cmake")
file(WRITE "${consumer_prefix_cache}"
    "set(CMAKE_PREFIX_PATH [==[${prefix_path_joined}]==] "
    "CACHE STRING \"\" FORCE)\n")

set(configure_command
    "${CMAKE_COMMAND}"
    -C "${consumer_prefix_cache}"
    -S "${consumer_source}"
    -B "${consumer_build}"
    -G "${CMAKE_GENERATOR_NAME}"
    "-DCMAKE_CXX_COMPILER=${CMAKE_CXX_COMPILER_PATH}"
    -DCMAKE_FIND_USE_PACKAGE_REGISTRY=OFF
    -DCMAKE_FIND_USE_SYSTEM_PACKAGE_REGISTRY=OFF)
if(DEFINED CMAKE_OSX_SYSROOT_VALUE AND
   NOT CMAKE_OSX_SYSROOT_VALUE STREQUAL "")
    list(APPEND configure_command
         "-DCMAKE_OSX_SYSROOT=${CMAKE_OSX_SYSROOT_VALUE}")
endif()
if(DEFINED CMAKE_GENERATOR_PLATFORM_NAME AND
   NOT CMAKE_GENERATOR_PLATFORM_NAME STREQUAL "")
    list(APPEND configure_command -A "${CMAKE_GENERATOR_PLATFORM_NAME}")
endif()
if(DEFINED CMAKE_GENERATOR_TOOLSET_NAME AND
   NOT CMAKE_GENERATOR_TOOLSET_NAME STREQUAL "")
    list(APPEND configure_command -T "${CMAKE_GENERATOR_TOOLSET_NAME}")
endif()
foreach(package_hint Eigen3 fmt SUNDIALS)
    string(TOUPPER "${package_hint}" package_hint_upper)
    set(package_hint_variable "${package_hint_upper}_CONFIG_DIR")
    if(DEFINED ${package_hint_variable} AND
       NOT "${${package_hint_variable}}" STREQUAL "")
        list(APPEND configure_command
             "-D${package_hint}_DIR=${${package_hint_variable}}")
    endif()
endforeach()
if(DEFINED CMAKE_MAKE_PROGRAM_PATH AND
   NOT CMAKE_MAKE_PROGRAM_PATH STREQUAL "")
    list(APPEND configure_command
         "-DCMAKE_MAKE_PROGRAM=${CMAKE_MAKE_PROGRAM_PATH}")
endif()
if(NOT DEFINED MULTI_CONFIG OR NOT MULTI_CONFIG)
    list(APPEND configure_command "-DCMAKE_BUILD_TYPE=${BUILD_CONFIG}")
endif()
run_checked("configuring the relocated independent consumer"
            ${configure_command})

include("${OPENMP_REFERENCE_CACHE}")
file(READ "${consumer_build}/CMakeCache.txt" consumer_cache)
string(FIND "${consumer_cache}"
       "\nCMAKE_PREFIX_PATH:STRING=${prefix_path_joined}\n"
       prefix_path_cache_position)
if(prefix_path_cache_position EQUAL -1)
    message(FATAL_ERROR
        "the relocated consumer did not preserve the complete prefix list "
        "'${prefix_path_joined}'")
endif()
function(require_forwarded_openmp_cache_value variable cache_type)
    if(DEFINED ${variable} AND NOT "${${variable}}" STREQUAL "")
        string(FIND "${consumer_cache}"
               "\n${variable}:${cache_type}=${${variable}}\n"
               cache_entry_position)
        if(cache_entry_position EQUAL -1)
            message(FATAL_ERROR
                "the relocated consumer did not preserve ${variable}")
        endif()
    endif()
endfunction()
require_forwarded_openmp_cache_value(OpenMP_CXX_FLAGS STRING)
require_forwarded_openmp_cache_value(OpenMP_CXX_INCLUDE_DIR PATH)
require_forwarded_openmp_cache_value(OpenMP_CXX_LIB_NAMES STRING)
foreach(openmp_library IN LISTS OpenMP_CXX_LIB_NAMES)
    require_forwarded_openmp_cache_value(
        "OpenMP_${openmp_library}_LIBRARY" FILEPATH)
endforeach()

run_checked(
    "building the relocated independent consumer"
    "${CMAKE_COMMAND}" --build "${consumer_build}" --config "${BUILD_CONFIG}")

get_filename_component(toolchain_runtime_directory
                       "${CMAKE_CXX_COMPILER_PATH}" DIRECTORY)

run_installed_consumer(orvd_installation_smoke)
run_installed_consumer(configuration_installation_smoke
    "${installed_track_geometry}" "${installed_vehicle_definition}"
    "${installed_startup_state}" "${installed_data_root}"
    "${installed_irw_vehicle_definition}" "${installed_irw_startup_state}")
run_installed_consumer(track_geometry_installation_smoke)
run_installed_consumer(track_irregularity_installation_smoke)
run_installed_consumer(interpolation_installation_smoke)
run_installed_consumer(wheel_rail_contact_installation_smoke)
run_installed_consumer(tyre_road_contact_installation_smoke)
run_installed_consumer(forces_installation_smoke)
run_installed_consumer(equilibrium_installation_smoke)
run_installed_consumer(scene_record_installation_smoke)
run_installed_consumer(scene_stream_installation_smoke)
# The installed project library saves a project into a directory of
# projects and reads it back; the directory is this test's own storage.
set(installed_consumer_vehicle_projects "${WORK_ROOT}/vehicle-projects")
file(MAKE_DIRECTORY "${installed_consumer_vehicle_projects}")
run_installed_consumer(vehicle_project_installation_smoke
    "${installed_consumer_vehicle_projects}" "${installed_data_root}")
run_installed_consumer(vehicle_project_editing_installation_smoke "${installed_data_root}")

set(project_simulation_result "${WORK_ROOT}/free-fall")
# Supply separately installed shared dependencies at launch. The installed command's own
# search path stays relative to its prefix, including after the prefix is moved.
if(WIN32)
    set(loader_path PATH)
    set(runtime_subdirectory "${INSTALL_BINDIR}")
elseif(APPLE)
    set(loader_path DYLD_LIBRARY_PATH)
    set(runtime_subdirectory "${INSTALL_LIBDIR}")
else()
    set(loader_path LD_LIBRARY_PATH)
    set(runtime_subdirectory "${INSTALL_LIBDIR}")
endif()
if(DEPENDENCY_PREFIX_PATH)
    cmake_path(CONVERT "$ENV{${loader_path}}" TO_CMAKE_PATH_LIST runtime_directories)
    foreach(prefix IN LISTS DEPENDENCY_PREFIX_PATH)
        list(APPEND runtime_directories "${prefix}/${runtime_subdirectory}")
    endforeach()
    cmake_path(CONVERT "${runtime_directories}" TO_NATIVE_PATH_LIST runtime_search_path)
    set(ENV{${loader_path}} "${runtime_search_path}")
endif()
run_checked("simulating a project with the relocated command"
    "${relocated_prefix}/${INSTALL_BINDIR}/orvd_simulate_project${EXECUTABLE_SUFFIX}"
    "${installed_data_root}/vehicle_modeling_web/project_templates/single_body.vehicle_project.json"
    --data-root "${installed_data_root}" --output "${project_simulation_result}")
file(STRINGS "${project_simulation_result}/COMPLETE" project_simulation_completion)
if(NOT project_simulation_completion MATCHES "^[1-9][0-9]* samples$")
    message(FATAL_ERROR "the relocated simulation did not publish its samples")
endif()
run_checked("simulating an installed mechanism with the relocated command"
    "${relocated_prefix}/${INSTALL_BINDIR}/orvd_simulate_project${EXECUTABLE_SUFFIX}"
    "${installed_data_root}/mechanism_library/double_pendulum/double_pendulum.vehicle_project.json"
    --data-root "${installed_data_root}" --output "${WORK_ROOT}/double-pendulum")
run_installed_consumer(vehicle_simulation_installation_smoke
    "${WORK_ROOT}/simulation-result" "${project_simulation_result}")
run_checked("reading a time window with the relocated result command"
    "${PYTHON_EXECUTABLE}" "${INSTALLATION_SOURCE_DIR}/read_free_fall_window.py"
    "${relocated_prefix}/${INSTALL_BINDIR}/orvd_read_simulation_results${EXECUTABLE_SUFFIX}"
    "${project_simulation_result}")

set(vtt_app "${installed_data_root}/vtt_control")
foreach(method IN ITEMS cvode_bdf2 radau5 newmark zhai)
    file(READ "${vtt_app}/integration_configurations/${method}.json" example)
    string(JSON selected GET "${example}" method)
    if(NOT selected STREQUAL method)
        message(FATAL_ERROR "the installed ${method} example selects ${selected}")
    endif()
endforeach()
run_checked("running closed-loop control from the relocated installation"
    "${PYTHON_EXECUTABLE}" -B "${vtt_app}/vtt_control.py" run --output "${WORK_ROOT}/vtt-control")
file(READ "${WORK_ROOT}/vtt-control/integration.json" integration)
string(JSON selected GET "${integration}" method)
string(JSON budget GET "${integration}" maximum_internal_steps_per_advance)
if(NOT selected STREQUAL "cvode_bdf5" OR NOT budget EQUAL 1000000)
    message(FATAL_ERROR "unexpected default integration settings: ${integration}")
endif()

# Reuse the recorded settings with one required tolerance removed.
set(tyre_tolerance tyre_lateral_force_absolute_tolerance_newtons)
string(JSON incomplete REMOVE "${integration}" "${tyre_tolerance}")
file(WRITE "${WORK_ROOT}/incomplete.json" "${incomplete}")
execute_process(
    COMMAND "${PYTHON_EXECUTABLE}" -B "${vtt_app}/vtt_control.py" run
            --integration-config "${WORK_ROOT}/incomplete.json" --output "${WORK_ROOT}/rejected"
    RESULT_VARIABLE status ERROR_VARIABLE diagnostic)
if(status EQUAL 0 OR EXISTS "${WORK_ROOT}/rejected" OR NOT diagnostic MATCHES "${tyre_tolerance}")
    message(FATAL_ERROR "expected rejection of the missing tyre tolerance: ${diagnostic}")
endif()

find_single_executable(drake_probe_executable drake_loading_probe
                       "${consumer_build}")
get_filename_component(drake_probe_runtime_directory
                       "${drake_probe_executable}" DIRECTORY)
set(drake_probe_runtime_directories
    "${drake_probe_runtime_directory};${toolchain_runtime_directory}")
run_checked("running the Drake-marker positive control"
            "${drake_probe_executable}")

execute_process(
    COMMAND "${CMAKE_COMMAND}"
            "-DCHECKED_EXECUTABLE=${drake_probe_executable}"
            "-DRUNTIME_SEARCH_DIRECTORIES=${drake_probe_runtime_directories}"
            -P "${INSTALLATION_SOURCE_DIR}/verify_runtime_dependencies.cmake"
    RESULT_VARIABLE positive_control_result
    OUTPUT_VARIABLE positive_control_output
    ERROR_VARIABLE positive_control_errors)
if("${positive_control_result}" STREQUAL "0")
    message(FATAL_ERROR
        "the runtime dependency checker accepted a running executable that "
        "loads a Drake-identified shared library")
endif()
if(NOT "${positive_control_output}${positive_control_errors}" MATCHES
       "runtime dependency closure contains shared Drake")
    message(FATAL_ERROR
        "the Drake-marker positive control failed for the wrong reason:\n"
        "${positive_control_output}${positive_control_errors}")
endif()

message(STATUS
    "Drake-marker positive control rejected because its runtime dependency "
    "closure contains shared Drake")
message(STATUS
    "eleven relocated find_package consumers, five integration methods, scene "
    "record round trip and runtime dependency discrimination all passed")
