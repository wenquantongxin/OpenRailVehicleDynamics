# OpenRailVehicleDynamics (ORVD) — top-level build
#
# Vendored common support, rigid topology, double pose math and the complete
# double-only rigid tree are buildable. The first-party runtime owns multibody
# state, versions and the typed cache workspace used by that internal tree
# target. BUILD_TESTING adds model-neutral self-checks. Product modules are wired
# in only when they gain a CMakeLists.txt; their order is set by the
# implementation roadmap.
#
# The first-party compile policy lives in cmake/OrvdFirstPartyTargetPolicy.cmake
# and is applied per target. Eigen and the CTest entry point are configured below.

cmake_minimum_required(VERSION 3.24)

include("${CMAKE_CURRENT_LIST_DIR}/cmake/OrvdPlatformToolchainBootstrap.cmake")
orvd_initialize_native_macos_toolchain()

project(OpenRailVehicleDynamics
    VERSION 0.0.0
    DESCRIPTION "Model-neutral, double-only C++ multibody runtime with no Drake runtime dependency"
    LANGUAGES CXX)

orvd_require_supported_macos_target()

# The C++ standard and extension mode are declared per target by
# orvd_configure_first_party_target. Global CMAKE_CXX_* defaults would also
# affect vendored and third-party targets.

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "" FORCE)
endif()

# Windows support is deliberately bound to the GNU-style GCC and Clang
# frontends, whose libgomp/libomp paths implement the OpenMP semantics used by
# the product and its executable toolchain gate. Native MSVC and clang-cl use a
# different OpenMP surface and are not partially supported.
if(WIN32 AND
   (CMAKE_CXX_COMPILER_ID STREQUAL "MSVC" OR
    CMAKE_CXX_COMPILER_FRONTEND_VARIANT STREQUAL "MSVC"))
    message(FATAL_ERROR
        "Windows ORVD builds require a GNU-style GCC or Clang frontend "
        "with libgomp or LLVM libomp; native MSVC and clang-cl are not "
        "supported")
endif()

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Every installed ORVD archive is a supported dependency of shared-module
# consumers such as Python bindings.  Build all targets from position-
# independent objects so one installed package serves both ordinary C++
# executables and shared libraries; consumers must not maintain a second ORVD
# build that differs only in code generation. The decision and its real-link
# acceptance criterion are recorded in ADR-0008.
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

# Imported targets from find_package are directory-scoped by default, which would
# leave the product boundary gate below unable to see a dependency that was
# perfectly visible where it was linked. A boundary check that can only inspect
# part of the graph reports a boundary it has not actually checked.
set(CMAKE_FIND_PACKAGE_TARGETS_GLOBAL ON)
list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/cmake")
include(GNUInstallDirs)
include(CMakePackageConfigHelpers)
include(OrvdFirstPartyTargetPolicy)
include(OrvdProductBoundaryGate)
include(OrvdStrictFloatingPointQualification)
orvd_require_strict_floating_point_qualification()
orvd_enable_strict_floating_point_compile_launcher()

# --- External dependencies ---
# Eigen is required outright: every multibody pass is Eigen arithmetic, so a
# build without it cannot produce anything useful and should fail at configure
# time rather than at the first compile error. CMake treats include directories
# from the imported Eigen3::Eigen target as SYSTEM by default, which keeps its
# diagnostics out of first-party output.
# G44 is the first SUNDIALS consumer. The dependency is exact and required:
# silently omitting the only admitted numerical backend would leave a build
# that advertises an advancer it cannot construct. Its installation prefix is
# supplied by the build environment and is never recorded in the source tree.
# Ceres still has no consumer and is therefore not searched or given a target.
find_package(Eigen3 3.4.0 EXACT CONFIG REQUIRED)
find_package(SUNDIALS 7.7.0 EXACT CONFIG REQUIRED
    COMPONENTS cvode nvecserial sunmatrixdense sunlinsoldense core)
# G59 admits deterministic parallel evaluation of the eight independent GZ18
# wheel-rail interfaces. OpenMP is a required product dependency: silently
# compiling a different serial product would make the numerical execution
# identity depend on an accidental configure-time discovery.
if(DEFINED CMAKE_PREFIX_PATH)
    set(_orvd_cmake_prefix_path_was_defined TRUE)
else()
    set(_orvd_cmake_prefix_path_was_defined FALSE)
endif()
set(_orvd_saved_cmake_prefix_path "${CMAKE_PREFIX_PATH}")
orvd_resolve_appleclang_openmp_prefix(_orvd_appleclang_openmp_prefix)
if(NOT "${_orvd_appleclang_openmp_prefix}" STREQUAL "")
    list(APPEND CMAKE_PREFIX_PATH "${_orvd_appleclang_openmp_prefix}")
    list(REMOVE_DUPLICATES CMAKE_PREFIX_PATH)
endif()
find_package(OpenMP REQUIRED COMPONENTS CXX)
if(_orvd_cmake_prefix_path_was_defined)
    set(CMAKE_PREFIX_PATH "${_orvd_saved_cmake_prefix_path}")
else()
    unset(CMAKE_PREFIX_PATH)
endif()
unset(_orvd_appleclang_openmp_prefix)
unset(_orvd_saved_cmake_prefix_path)
unset(_orvd_cmake_prefix_path_was_defined)

# fmt is required by the vendored Drake source: its public headers include
# fmt/format.h and specialise fmt::formatter. G46 pins 9.1.0 to the version
# carried by the offline source bundle, so development and installed-package
# modes consume the same declared interface.
#
# PATH-derived prefixes are excluded for this search. An unrelated toolchain on
# PATH — a conda environment, say — otherwise supplies its own fmt, whose
# directory lands in every consumer's RUNPATH and takes the C++ runtime with it.
# The result is an executable that links cleanly and cannot start, which is worse
# than a build failure because it survives every check that stops at linking.
find_package(fmt 9.1.0 EXACT CONFIG REQUIRED NO_SYSTEM_ENVIRONMENT_PATH)
find_package(nlohmann_json 3.12.0 EXACT CONFIG REQUIRED
    NO_SYSTEM_ENVIRONMENT_PATH)

# --- Module graph, wired in as each module is implemented ---
# Dependency direction: multibody_runtime + internal rigid tree
#   -> multibody_model -> forces -> system_assembly -> integrators.
# multibody_constraints closes chains of bodies. It needs multibody_model alone,
# and system_assembly is its first consumer.
# scene_observation reads multibody_model, forces and track_geometry to
# produce renderer-independent scene data; scene_record writes and reads it
# on disk. Neither is an upstream of any dynamics module.
# Control owns state-explicit sampled algorithms, while actuation owns
# state-explicit command-conditioning laws. Both are independent of vehicle
# topology; configuration is their first typed asset consumer.
# Track geometry and the wheel-rail contact core also feed the typed force
# plans; configuration consumes those lower layers, and equilibrium solves for
# what its inputs otherwise state.
# vehicle_project edits configuration values and generates the records a
# vehicle assembly consumes. vehicle_project_editing is the command layer over
# one project: validated element edits with undo, the solves of equilibrium,
# checking and a preview.
# These listed directories are the product module roots. Every non-imported
# target defined in one of them or a descendant is subject to the Drake boundary
# gate below. A new target inside a listed module needs no registration; a new
# top-level product module must be added to this list.
# tests/ is deliberately absent: the Drake-backed reference targets live there and
# are supposed to link Drake.
set(ORVD_PRODUCT_MODULE_DIRECTORIES
    external/drake_mbtree
    external/radau5
    libs/control
    libs/actuation
    libs/interpolation
    libs/track_geometry
    libs/track_irregularity
    libs/wheel_rail_contact
    libs/tyre_road_contact
    libs/multibody_runtime
    libs/multibody_model
    libs/multibody_constraints
    libs/forces
    libs/system_assembly
    libs/integrators
    libs/configuration
    libs/vehicle_project
    libs/vehicle_project_editing
    libs/scene_observation
    libs/vehicle_simulation
    libs/scene_record
    libs/scene_stream
    libs/equilibrium
    apps/vehicle_modeling_web
    apps/vtt_control)
foreach(product_module_relative_path IN LISTS ORVD_PRODUCT_MODULE_DIRECTORIES)
    if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/${product_module_relative_path}/CMakeLists.txt")
        add_subdirectory(${product_module_relative_path})
    endif()
endforeach()

# Development-time tooling. These directories are not product modules:
# nothing in them is installed or exported, and no product target links them.
add_subdirectory(tools/profile_conversion)
add_subdirectory(tools/tyre_conversion)
add_subdirectory(tools/dynamics_qualification)
add_subdirectory(tools/scene_export)

option(ORVD_BUILD_SIMPACK_REALTIME_TOOLS
       "Build the optional SIMPACK Realtime component and tools" OFF)
set(ORVD_SIMPACK_ROOT "/opt/Simpack-2021x" CACHE PATH
    "SIMPACK installation root used by the optional Realtime tools")
if(ORVD_BUILD_SIMPACK_REALTIME_TOOLS)
    if(NOT CMAKE_SYSTEM_NAME STREQUAL "Linux")
        message(FATAL_ERROR
            "ORVD_BUILD_SIMPACK_REALTIME_TOOLS is supported only on Linux")
    endif()
    set(ORVD_SIMPACK_REALTIME_INCLUDE_DIRECTORY
        "${ORVD_SIMPACK_ROOT}/run/realtime")
    set(ORVD_SIMPACK_REALTIME_LIBRARY
        "${ORVD_SIMPACK_ROOT}/run/realtime/linux64/libspck_rt.a")
    if(NOT EXISTS
       "${ORVD_SIMPACK_REALTIME_INCLUDE_DIRECTORY}/spck_rt.h")
        message(FATAL_ERROR
            "SIMPACK Realtime header was not found below "
            "ORVD_SIMPACK_ROOT='${ORVD_SIMPACK_ROOT}'")
    endif()
    if(NOT EXISTS "${ORVD_SIMPACK_REALTIME_LIBRARY}")
        message(FATAL_ERROR
            "SIMPACK Realtime static library was not found below "
            "ORVD_SIMPACK_ROOT='${ORVD_SIMPACK_ROOT}'")
    endif()
    find_package(Threads REQUIRED)
    add_library(SIMPACKRealtime::spck_rt STATIC IMPORTED GLOBAL)
    set_target_properties(SIMPACKRealtime::spck_rt PROPERTIES
        IMPORTED_LOCATION "${ORVD_SIMPACK_REALTIME_LIBRARY}"
        INTERFACE_INCLUDE_DIRECTORIES
            "${ORVD_SIMPACK_REALTIME_INCLUDE_DIRECTORY}")
    add_subdirectory(tools/simpack_realtime)
    # The high-level runner is an optional installed product component. Keep it
    # inside the same dependency-boundary audit as the always-built modules.
    list(APPEND ORVD_PRODUCT_MODULE_DIRECTORIES tools/simpack_realtime)
endif()

option(ORVD_BUILD_CONTACT_RS
       "Build the optional CONTACT-rs wheel-rail contact solver" OFF)
set(ORVD_CONTACT_RS_ROOT "" CACHE PATH
    "CONTACT-rs installation root with include/contact_rs.h and lib/libcontact_rs_c.so")
if(ORVD_BUILD_CONTACT_RS)
    set(ORVD_CONTACT_RS_LIBRARY "${ORVD_CONTACT_RS_ROOT}/lib/libcontact_rs_c.so")
    if(NOT EXISTS "${ORVD_CONTACT_RS_ROOT}/include/contact_rs.h" OR
       NOT EXISTS "${ORVD_CONTACT_RS_LIBRARY}")
        message(FATAL_ERROR
            "CONTACT-rs header and library were not found below "
            "ORVD_CONTACT_RS_ROOT='${ORVD_CONTACT_RS_ROOT}'")
    endif()
    add_library(ContactRs::contact_rs_c SHARED IMPORTED GLOBAL)
    set_target_properties(ContactRs::contact_rs_c PROPERTIES
        IMPORTED_LOCATION "${ORVD_CONTACT_RS_LIBRARY}"
        IMPORTED_NO_SONAME TRUE
        INTERFACE_INCLUDE_DIRECTORIES "${ORVD_CONTACT_RS_ROOT}/include")
    # Development-time tooling as above: neither installed nor exported.
    add_subdirectory(tools/contact_rs)
    add_subdirectory(apps/non_hertzian_contact_simulation)
endif()

option(ORVD_BUILD_STATE_STREAM "Build the optional Linux UDP state stream component" OFF)
set(ORVD_STATE_STREAM_COMPONENT_BUILT FALSE)
if(ORVD_BUILD_STATE_STREAM)
    if(NOT CMAKE_SYSTEM_NAME STREQUAL "Linux")
        message(FATAL_ERROR "ORVD_BUILD_STATE_STREAM currently supports Linux senders")
    endif()
    add_subdirectory(tools/state_stream)
    list(APPEND ORVD_PRODUCT_MODULE_DIRECTORIES tools/state_stream)
    set(ORVD_STATE_STREAM_COMPONENT_BUILT TRUE)
endif()

# --- Installable package ---
set(ORVD_PRODUCT_COMMANDS
    orvd_vehicle_modeling_service
    orvd_simulate_project
    orvd_read_simulation_results
    orvd_simulate_vtt_ea)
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
    set_target_properties(${ORVD_PRODUCT_COMMANDS} PROPERTIES
        INSTALL_RPATH "${command_rpath}" INSTALL_RPATH_USE_LINK_PATH FALSE)
endif()
install(TARGETS ${ORVD_PRODUCT_COMMANDS} RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})

# The installable first-party targets form the documented surface. The
# rigid-tree archive is exported only because a static modelling archive must
# retain its private implementation link edge; no vendored or proprietary
# SIMPACK ABI header is installed.
set(ORVD_INSTALL_TARGETS
    orvd_control
    orvd_actuation
    orvd_interpolation
    orvd_track_geometry
    orvd_track_irregularity
    orvd_wheel_rail_contact
    orvd_tyre_road_contact
    orvd_configuration
    orvd_vehicle_project
    orvd_vehicle_project_editing
    orvd_multibody_runtime
    orvd_multibody_model
    orvd_multibody_constraints
    orvd_forces
    orvd_system_assembly
    orvd_integrators
    orvd_scene_observation
    orvd_vehicle_simulation
    orvd_equilibrium
    orvd_scene_record
    orvd_scene_stream
    orvd_rigid_multibody_tree)
install(TARGETS ${ORVD_INSTALL_TARGETS}
        EXPORT OpenRailVehicleDynamicsTargets
        ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
        LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
        RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})

foreach(orvd_public_module
        control actuation interpolation track_geometry track_irregularity
        wheel_rail_contact tyre_road_contact
        configuration vehicle_project vehicle_project_editing multibody_runtime
        multibody_model multibody_constraints forces system_assembly
        integrators scene_observation vehicle_simulation equilibrium scene_record scene_stream)
    install(DIRECTORY
            "${CMAKE_CURRENT_SOURCE_DIR}/libs/${orvd_public_module}/include/"
            DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}
            FILES_MATCHING PATTERN "*.h")
endforeach()

install(DIRECTORY
        "${CMAKE_CURRENT_SOURCE_DIR}/track_library/geometries/"
        DESTINATION
        "${CMAKE_INSTALL_DATADIR}/OpenRailVehicleDynamics/track_library/geometries"
        FILES_MATCHING PATTERN "*.json")

install(DIRECTORY
        "${CMAKE_CURRENT_SOURCE_DIR}/track_library/cross_sections/"
        DESTINATION
        "${CMAKE_INSTALL_DATADIR}/OpenRailVehicleDynamics/track_library/cross_sections"
        FILES_MATCHING PATTERN "*.json")

install(DIRECTORY
        "${CMAKE_CURRENT_SOURCE_DIR}/track_library/rail_profiles/"
        DESTINATION
        "${CMAKE_INSTALL_DATADIR}/OpenRailVehicleDynamics/track_library/rail_profiles"
        FILES_MATCHING PATTERN "*.json")

install(DIRECTORY
        "${CMAKE_CURRENT_SOURCE_DIR}/track_library/irregularities/"
        DESTINATION
        "${CMAKE_INSTALL_DATADIR}/OpenRailVehicleDynamics/track_library/irregularities"
        FILES_MATCHING PATTERN "*.json")

install(DIRECTORY
        "${CMAKE_CURRENT_SOURCE_DIR}/vehicle_library/"
        DESTINATION
        "${CMAKE_INSTALL_DATADIR}/OpenRailVehicleDynamics/vehicle_library"
        FILES_MATCHING PATTERN "*.json"
        PATTERN "reference_models" EXCLUDE)

install(DIRECTORY
        "${CMAKE_CURRENT_SOURCE_DIR}/mechanism_library/"
        DESTINATION
        "${CMAKE_INSTALL_DATADIR}/OpenRailVehicleDynamics/mechanism_library"
        FILES_MATCHING PATTERN "*.json")

install(DIRECTORY
        "${CMAKE_CURRENT_SOURCE_DIR}/controller_library/"
        DESTINATION
        "${CMAKE_INSTALL_DATADIR}/OpenRailVehicleDynamics/controller_library"
        FILES_MATCHING PATTERN "*.json")

set(ORVD_INSTALL_CMAKEDIR
    "${CMAKE_INSTALL_LIBDIR}/cmake/OpenRailVehicleDynamics")
if(TARGET orvd_irw_simpack_realtime_runner)
    set(ORVD_SIMPACK_REALTIME_COMPONENT_BUILT TRUE)
else()
    set(ORVD_SIMPACK_REALTIME_COMPONENT_BUILT FALSE)
endif()
configure_package_config_file(
    "${CMAKE_CURRENT_SOURCE_DIR}/cmake/OpenRailVehicleDynamicsConfig.cmake.in"
    "${CMAKE_CURRENT_BINARY_DIR}/OpenRailVehicleDynamicsConfig.cmake"
    INSTALL_DESTINATION "${ORVD_INSTALL_CMAKEDIR}")
write_basic_package_version_file(
    "${CMAKE_CURRENT_BINARY_DIR}/OpenRailVehicleDynamicsConfigVersion.cmake"
    VERSION "${PROJECT_VERSION}"
    COMPATIBILITY ExactVersion)
install(EXPORT OpenRailVehicleDynamicsTargets
        FILE OpenRailVehicleDynamicsTargets.cmake
        NAMESPACE ORVD::
        DESTINATION "${ORVD_INSTALL_CMAKEDIR}")
if(TARGET orvd_irw_simpack_realtime_runner)
    install(TARGETS orvd_irw_simpack_realtime_runner orvd_simpack_realtime_direct_call
            EXPORT OpenRailVehicleDynamicsSimpackRealtimeTargets
            ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
            LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
            RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
    install(DIRECTORY
            "${CMAKE_CURRENT_SOURCE_DIR}/tools/simpack_realtime/include/"
            DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}
            FILES_MATCHING PATTERN "*.h")
    install(EXPORT OpenRailVehicleDynamicsSimpackRealtimeTargets
            FILE OpenRailVehicleDynamicsSimpackRealtimeTargets.cmake
            NAMESPACE ORVD::
            DESTINATION "${ORVD_INSTALL_CMAKEDIR}")
endif()
install(FILES
        "${CMAKE_CURRENT_BINARY_DIR}/OpenRailVehicleDynamicsConfig.cmake"
        "${CMAKE_CURRENT_BINARY_DIR}/OpenRailVehicleDynamicsConfigVersion.cmake"
        "${CMAKE_CURRENT_SOURCE_DIR}/cmake/OrvdPlatformToolchainBootstrap.cmake"
        DESTINATION "${ORVD_INSTALL_CMAKEDIR}")
if(TARGET orvd_state_stream)
    install(TARGETS orvd_state_stream EXPORT OpenRailVehicleDynamicsStateStreamTargets
        ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR})
    install(DIRECTORY tools/state_stream/include/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
    install(EXPORT OpenRailVehicleDynamicsStateStreamTargets NAMESPACE ORVD::
        DESTINATION "${ORVD_INSTALL_CMAKEDIR}")
    install(FILES tools/state_stream/README.md
        DESTINATION "${CMAKE_INSTALL_DATAROOTDIR}/OpenRailVehicleDynamics/state_stream")
endif()
install(FILES libs/scene_stream/README.md libs/scene_stream/receive_state_stream.py
    DESTINATION "${CMAKE_INSTALL_DATAROOTDIR}/OpenRailVehicleDynamics/scene_stream")
install(FILES
        NOTICE
        LICENSE
        external/drake_mbtree/LICENSE.TXT
        external/drake_mbtree/LICENSE.Apache-2.0.txt
        external/drake_mbtree/DRAKE_SOURCE_MODIFICATIONS.md
        external/radau5/LICENSE.UNIGE.txt
        external/radau5/SOURCE_DISPOSITION.txt
        external/radau5/RADAU5_SOURCE_MODIFICATIONS.md
        DESTINATION "${CMAKE_INSTALL_DATAROOTDIR}/doc/OpenRailVehicleDynamics")

# include(CTest) defines BUILD_TESTING (default ON) and configures CTest.
include(CTest)
option(ORVD_BUILD_DRAKE_REFERENCE_TESTS
       "Build the Drake-backed reference tests" OFF)
if(ORVD_BUILD_DRAKE_REFERENCE_TESTS AND NOT BUILD_TESTING)
    message(FATAL_ERROR
        "ORVD_BUILD_DRAKE_REFERENCE_TESTS requires BUILD_TESTING=ON")
endif()
if(BUILD_TESTING)
    add_subdirectory(tests)
endif()

# After every add_subdirectory(), including the test tree, so that a target
# defined in a later file is still seen. Not a proof that none can escape:
# cmake_language(DEFER) can change the graph after this has run, and a
# directory-scoped imported target is invisible from here. What carries a
# guarantee is the built-artefact check in tests/orvd_candidate/. Unconditional,
# and in
# particular independent of ORVD_BUILD_DRAKE_REFERENCE_TESTS — that option is
# exactly when Drake is in the graph, which is exactly when this must be checked.
orvd_verify_product_targets_have_no_drake_dependency(
    ${ORVD_PRODUCT_MODULE_DIRECTORIES})


message(STATUS
    "ORVD ${PROJECT_VERSION} — product targets configured")
