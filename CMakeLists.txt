# Kinova Gen3 low-level C++ driver.
#
# Targets Linux/aarch64 (NVIDIA Jetson). CANNOT build on macOS: the KORTEX SDK
# and the RT APIs used by later tasks are Linux-only. Build natively on the
# Jetson:
#     cmake -S . -B build \
#       -DCMAKE_PREFIX_PATH=/usr/local/lib/python3.10/dist-packages/cmeel.prefix \
#       && cmake --build build -j && ctest --test-dir build --output-on-failure
#
# VERIFIED WORKING CMAKE_PREFIX_PATH (for find_package(pinocchio)):
#     /usr/local/lib/python3.10/dist-packages/cmeel.prefix
# (pinocchioConfig.cmake lives at <prefix>/lib/cmake/pinocchio/.)

cmake_minimum_required(VERSION 3.16)

# --- version -------------------------------------------------------------------
# package.xml is the SINGLE SOURCE OF TRUTH for the release number, and CMake
# reads it rather than repeating it. It has to be that way round: ROS tooling
# parses package.xml as static XML and cannot run CMake to ask, so that file is
# the one number that genuinely cannot be generated. Repeating it here and
# checking the two agree would be policing a duplication instead of removing it.
#
# Bumping a release therefore means editing package.xml and nothing else.
file(READ "${CMAKE_CURRENT_SOURCE_DIR}/package.xml" _kinova_pkg_xml)
if(NOT _kinova_pkg_xml MATCHES "<version>([0-9]+\\.[0-9]+\\.[0-9]+)</version>")
    message(FATAL_ERROR
        "Could not read a semantic <version> out of package.xml. That file is the "
        "single source of truth for the release number -- fix it there.")
endif()
set(KINOVA_VERSION "${CMAKE_MATCH_1}")
unset(_kinova_pkg_xml)

project(kinova_gen3_driver VERSION ${KINOVA_VERSION} LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()
add_compile_options(-O2 -Wall -Wextra -Wno-deprecated-declarations)

# --- real-robot (KORTEX) build switch -----------------------------------------
# OFF (default): SIM-ONLY build. KortexTransport is NOT compiled or linked, no
# KORTEX headers are required, and the app gets -DKINOVA_NO_KORTEX so the real
# --ip path is #ifdef'd out. This is the only configuration that links on the
# Jetson today when no aarch64 KORTEX C++ lib is installed (an x86-64
# libKortexApiCpp.a will not link into an aarch64 binary).
#
# ON: compile + link the real KortexTransport path. Requires an aarch64 build of
# the KORTEX C++ SDK with KORTEX_HW_DIR pointing at it. Enable later for the
# robot-in-the-loop bring-up:
#     cmake .. -DKINOVA_ENABLE_KORTEX=ON -DKORTEX_HW_DIR=/path/to/aarch64/kortex_hardware
option(KINOVA_ENABLE_KORTEX
    "Compile/link the real KortexTransport path (needs an aarch64 KORTEX C++ SDK)" OFF)

if(KINOVA_ENABLE_KORTEX)
    # --- locate kortex_hardware (vendored KORTEX SDK) -------------------------
    # Override with -DKORTEX_HW_DIR=/path/to/kortex_hardware if it lives elsewhere.
    set(KORTEX_HW_DIR "$ENV{HOME}/rtos_testing/cpp/kortex_hardware" CACHE PATH
        "Path to kortex_hardware (KORTEX API headers + static lib)")

    # Guard on a header that actually exists in this SDK layout. Only validated
    # when KORTEX is enabled, so a box without KORTEX headers can still build sim.
    if(NOT EXISTS "${KORTEX_HW_DIR}/include/client/RouterClient.h")
        message(FATAL_ERROR
            "KINOVA_ENABLE_KORTEX=ON but cannot find KORTEX API headers under "
            "${KORTEX_HW_DIR}/include. Pass -DKORTEX_HW_DIR=/path/to/kortex_hardware.")
    endif()

    set(KORTEX_INCLUDE_DIRS
        ${KORTEX_HW_DIR}/include
        ${KORTEX_HW_DIR}/include/client
        ${KORTEX_HW_DIR}/include/client_stubs
        ${KORTEX_HW_DIR}/include/common
        ${KORTEX_HW_DIR}/include/messages
        ${KORTEX_HW_DIR}/include/google
    )
    set(KORTEX_LIB ${KORTEX_HW_DIR}/lib/release/libKortexApiCpp.a)
    # The library links KORTEX through this IMPORTED target, not the bare path.
    # A static library's PRIVATE link deps are exported with it, so a path here
    # would be baked into the installed kinova_lowlevelTargets.cmake. The target
    # name is exported instead, and the installed config re-creates it from the
    # consumer's KORTEX_HW_DIR (#50).
    add_library(kinova_lowlevel::kortex_api STATIC IMPORTED)
    set_target_properties(kinova_lowlevel::kortex_api PROPERTIES
        IMPORTED_LOCATION ${KORTEX_LIB})
endif()

# --- pinocchio ----------------------------------------------------------------
# Requires -DCMAKE_PREFIX_PATH pointing at the cmeel.prefix (see header above).
# 3.0: Dynamics uses Frame::parentJoint, which 2.x does not have.
find_package(pinocchio 3.0 REQUIRED)
find_package(Eigen3 REQUIRED)

# --- driver library -----------------------------------------------------------
# The KORTEX-dependent source (kortex_transport.cpp) is only compiled into the
# library when KINOVA_ENABLE_KORTEX=ON. The rest of the units are KORTEX-free
# (pimpl keeps KORTEX headers out of the public interface).
set(KINOVA_LIB_SOURCES
    src/dynamics.cpp
    src/momentum_observer.cpp
    src/contact_monitor.cpp
    src/contact_replay.cpp
    src/cartesian.cpp
    src/telemetry.cpp
    src/telemetry_consumers.cpp
    src/rt_system.cpp
    src/sim_transport.cpp
    src/gripper_controller.cpp
    src/joint_torque_mode.cpp
    src/float_mode.cpp
    src/cartesian_impedance_mode.cpp
    src/diff_ik.cpp
    src/joint_impedance_mode.cpp
    src/joint_position_mode.cpp
    src/joint_velocity_mode.cpp
    src/velocity_reference.cpp
    src/rt_executor.cpp
    src/arm_link.cpp
    src/arm_route.cpp
    src/interface/trajectory_executor.cpp
    src/interface/supervisor.cpp
    src/interface/arbiter.cpp
    src/interface/streaming_session.cpp
    src/interface/gains.cpp
    src/interface/contact.cpp
    src/interface/joint_limits.cpp)
if(KINOVA_ENABLE_KORTEX)
    list(APPEND KINOVA_LIB_SOURCES src/kortex_transport.cpp)
endif()

add_library(kinova_lowlevel ${KINOVA_LIB_SOURCES})
target_include_directories(kinova_lowlevel PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>)
target_link_libraries(kinova_lowlevel PUBLIC pinocchio::pinocchio pthread)

if(KINOVA_ENABLE_KORTEX)
    # KORTEX SDK: only kortex_transport.cpp pulls these headers in. KORTEX is
    # built C++14; links into our C++17 build. _OS_UNIX selects the POSIX socket
    # headers inside the KORTEX transport headers.
    target_include_directories(kinova_lowlevel PRIVATE ${KORTEX_INCLUDE_DIRS})
    target_compile_definitions(kinova_lowlevel PRIVATE _OS_UNIX)
    target_link_libraries(kinova_lowlevel PRIVATE kinova_lowlevel::kortex_api dl)
endif()

# --- install / export (b1: find_package(kinova_lowlevel CONFIG) support) ------
# Lets a downstream repo (e.g. the ROS2 wrapper) consume this core via
# find_package(kinova_lowlevel CONFIG) + kinova_lowlevel::kinova_lowlevel,
# without changing the default in-tree sim build above.
include(GNUInstallDirs)
include(CMakePackageConfigHelpers)
install(TARGETS kinova_lowlevel EXPORT kinova_lowlevelTargets
        ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
        LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
        RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
install(DIRECTORY include/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
install(EXPORT kinova_lowlevelTargets NAMESPACE kinova_lowlevel::
        DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/kinova_lowlevel)
configure_package_config_file(cmake/kinova_lowlevelConfig.cmake.in
        ${CMAKE_CURRENT_BINARY_DIR}/kinova_lowlevelConfig.cmake
        INSTALL_DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/kinova_lowlevel)
# SameMajorVersion, because from 1.0 on a MINOR bump is additive by policy (see
# "Versioning" in CONTRIBUTING.md): 1.1.0 satisfies a request for 1.0, 2.0.0
# refuses it. Without this file a consumer CANNOT request a version at all --
# CMake rejects a versioned find_package when the package ships no version file.
write_basic_package_version_file(
        ${CMAKE_CURRENT_BINARY_DIR}/kinova_lowlevelConfigVersion.cmake
        VERSION ${PROJECT_VERSION}
        COMPATIBILITY SameMajorVersion)
install(FILES ${CMAKE_CURRENT_BINARY_DIR}/kinova_lowlevelConfig.cmake
              ${CMAKE_CURRENT_BINARY_DIR}/kinova_lowlevelConfigVersion.cmake
        DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/kinova_lowlevel)

# --- apps ---------------------------------------------------------------------
# benchmark_grav_comp runs JointTorqueMode (zero feedforward, i.e. gravity
# compensation) through the RtExecutor and reports timing. Verified with --sim
# (SimTransport); the real KORTEX path is compiled in but only built/linked,
# never exercised while the robot is off.
add_executable(benchmark_grav_comp apps/benchmark_grav_comp.cpp)
target_link_libraries(benchmark_grav_comp PRIVATE kinova_lowlevel Eigen3::Eigen)
target_include_directories(benchmark_grav_comp PRIVATE include)
if(KINOVA_ENABLE_KORTEX)
    # Real-robot build: KortexTransport is compiled into the library and the
    # KORTEX include dirs / -D_OS_UNIX are needed where the app references the
    # KortexTransport header. The real --ip path is active (no KINOVA_NO_KORTEX).
    target_include_directories(benchmark_grav_comp PRIVATE ${KORTEX_INCLUDE_DIRS})
    target_compile_definitions(benchmark_grav_comp PRIVATE _OS_UNIX)
else()
    # SIM-ONLY build (default). KINOVA_NO_KORTEX #ifdef's out the KortexTransport
    # reference so no KORTEX symbols are demanded -- required on the Jetson, where
    # the vendored libKortexApiCpp.a is x86-64 only and would fail to link into an
    # aarch64 executable.
    target_compile_definitions(benchmark_grav_comp PRIVATE KINOVA_NO_KORTEX)
endif()

# benchmark_joint_impedance runs JointImpedanceMode through the RtExecutor and
# reports timing -- the baseline instrument for the target-feedforward work.
# Verified with --sim (SimTransport), same posture as the cartesian benchmark.
add_executable(benchmark_joint_impedance apps/benchmark_joint_impedance.cpp)
target_link_libraries(benchmark_joint_impedance PRIVATE kinova_lowlevel Eigen3::Eigen)
target_include_directories(benchmark_joint_impedance PRIVATE include)
if(KINOVA_ENABLE_KORTEX)
    target_include_directories(benchmark_joint_impedance PRIVATE ${KORTEX_INCLUDE_DIRS})
    target_compile_definitions(benchmark_joint_impedance PRIVATE _OS_UNIX)
else()
    target_compile_definitions(benchmark_joint_impedance PRIVATE KINOVA_NO_KORTEX)
endif()

# benchmark_joint_position runs JointPositionMode through the RtExecutor and
# reports timing -- the instrument for changes to the position-mode clamp.
# --past-limit starts the sim with joint 4 past its lower limit. Verified with --sim.
add_executable(benchmark_joint_position apps/benchmark_joint_position.cpp)
target_link_libraries(benchmark_joint_position PRIVATE kinova_lowlevel Eigen3::Eigen)
target_include_directories(benchmark_joint_position PRIVATE include)
if(KINOVA_ENABLE_KORTEX)
    target_include_directories(benchmark_joint_position PRIVATE ${KORTEX_INCLUDE_DIRS})
    target_compile_definitions(benchmark_joint_position PRIVATE _OS_UNIX)
else()
    target_compile_definitions(benchmark_joint_position PRIVATE KINOVA_NO_KORTEX)
endif()

# benchmark_cartesian_impedance runs CartesianImpedanceMode through the
# RtExecutor and reports timing. Verified with --sim (SimTransport); the real
# KORTEX path is compiled in but only built/linked, never exercised while the
# robot is off.
add_executable(benchmark_cartesian_impedance apps/benchmark_cartesian_impedance.cpp)
target_link_libraries(benchmark_cartesian_impedance PRIVATE kinova_lowlevel Eigen3::Eigen)
target_include_directories(benchmark_cartesian_impedance PRIVATE include)
if(KINOVA_ENABLE_KORTEX)
    # Real-robot build: KortexTransport is compiled into the library and the
    # KORTEX include dirs / -D_OS_UNIX are needed where the app references the
    # KortexTransport header. The real --ip path is active (no KINOVA_NO_KORTEX).
    target_include_directories(benchmark_cartesian_impedance PRIVATE ${KORTEX_INCLUDE_DIRS})
    target_compile_definitions(benchmark_cartesian_impedance PRIVATE _OS_UNIX)
else()
    # SIM-ONLY build (default). KINOVA_NO_KORTEX #ifdef's out the KortexTransport
    # reference so no KORTEX symbols are demanded -- required on the Jetson, where
    # the vendored libKortexApiCpp.a is x86-64 only and would fail to link into an
    # aarch64 executable.
    target_compile_definitions(benchmark_cartesian_impedance PRIVATE KINOVA_NO_KORTEX)
endif()

# benchmark_joint_velocity runs JointVelocityMode through the RtExecutor and
# reports timing, with --kind {joint,twist} isolating the DLS + null-space cost
# of the twist path from the pass-through native path. Verified with --sim
# (SimTransport); no KORTEX dependency (JointVelocityMode never touches the
# transport directly), so this target links the same way with or without KORTEX.
add_executable(benchmark_joint_velocity apps/benchmark_joint_velocity.cpp)
target_link_libraries(benchmark_joint_velocity PRIVATE kinova_lowlevel Eigen3::Eigen)
target_include_directories(benchmark_joint_velocity PRIVATE include)
if(KINOVA_ENABLE_KORTEX)
    target_include_directories(benchmark_joint_velocity PRIVATE ${KORTEX_INCLUDE_DIRS})
    target_compile_definitions(benchmark_joint_velocity PRIVATE _OS_UNIX)
else()
    target_compile_definitions(benchmark_joint_velocity PRIVATE KINOVA_NO_KORTEX)
endif()

# joint_position_check drives JointPositionMode through the RtExecutor. This is
# the hardware validation harness for joint-space position control -- see
# docs/integration/joint_position_hardware_check.md. --dry-run is READ-ONLY and
# never enters low-level servoing.
add_executable(joint_position_check apps/joint_position_check.cpp)
target_link_libraries(joint_position_check PRIVATE kinova_lowlevel Eigen3::Eigen)
target_include_directories(joint_position_check PRIVATE include)
if(KINOVA_ENABLE_KORTEX)
    # Real-robot build: KortexTransport is compiled into the library and the
    # KORTEX include dirs / -D_OS_UNIX are needed where the app references the
    # KortexTransport header. The real --ip path is active (no KINOVA_NO_KORTEX).
    target_include_directories(joint_position_check PRIVATE ${KORTEX_INCLUDE_DIRS})
    target_compile_definitions(joint_position_check PRIVATE _OS_UNIX)
else()
    # SIM-ONLY build (default). KINOVA_NO_KORTEX #ifdef's out the KortexTransport
    # reference so no KORTEX symbols are demanded -- required on the Jetson, where
    # the vendored libKortexApiCpp.a is x86-64 only and would fail to link into an
    # aarch64 executable.
    target_compile_definitions(joint_position_check PRIVATE KINOVA_NO_KORTEX)
endif()

# TEMPORARY bring-up harness — delete this target with the app once validated.
# stream_check drives the streaming setpoint tier on the arm: stream, then
# deliberately STOP to exercise the mode's watchdog, resume, and close. The unit
# tests cannot prove what the ARM does when a stream goes stale, because
# SimTransport is a static echo. --dry-run is READ-ONLY.
add_executable(stream_check apps/stream_check.cpp)
target_link_libraries(stream_check PRIVATE kinova_lowlevel Eigen3::Eigen)
target_include_directories(stream_check PRIVATE include)
if(KINOVA_ENABLE_KORTEX)
    target_include_directories(stream_check PRIVATE ${KORTEX_INCLUDE_DIRS})
    target_compile_definitions(stream_check PRIVATE _OS_UNIX)
else()
    target_compile_definitions(stream_check PRIVATE KINOVA_NO_KORTEX)
endif()

# TEMPORARY bring-up harness — delete this target with the app once answered.
# velocity_probe answers ONE question: does this arm honour ActuatorMode::kVelocity?
# That path is mapped in KortexTransport but has never been driven by any
# ControlMode, and cannot be settled in sim (SimTransport is a static echo with no
# plant). The whole streaming-setpoint design rests on it, so the probe runs first.
# --dry-run is READ-ONLY. Defaults are deliberately tiny and the command is ramped.
add_executable(velocity_probe apps/velocity_probe.cpp)
target_link_libraries(velocity_probe PRIVATE kinova_lowlevel Eigen3::Eigen)
target_include_directories(velocity_probe PRIVATE include)
if(KINOVA_ENABLE_KORTEX)
    target_include_directories(velocity_probe PRIVATE ${KORTEX_INCLUDE_DIRS})
    target_compile_definitions(velocity_probe PRIVATE _OS_UNIX)
else()
    target_compile_definitions(velocity_probe PRIVATE KINOVA_NO_KORTEX)
endif()

# TEMPORARY bring-up harness — delete this target with the app once validated.
# velocity_hold_check answers the three hardware questions the 1.1.1 change to
# JointVelocityMode (#34) leaves open: does a zero command hold, does a dead
# stream freeze at measured q, does the 0.1 rad leash stay dormant while
# tracking. --dry-run is READ-ONLY; every motion is one joint, small, ramped.
add_executable(velocity_hold_check apps/velocity_hold_check.cpp)
target_link_libraries(velocity_hold_check PRIVATE kinova_lowlevel Eigen3::Eigen)
target_include_directories(velocity_hold_check PRIVATE include)
if(KINOVA_ENABLE_KORTEX)
    target_include_directories(velocity_hold_check PRIVATE ${KORTEX_INCLUDE_DIRS})
    target_compile_definitions(velocity_hold_check PRIVATE _OS_UNIX)
else()
    target_compile_definitions(velocity_hold_check PRIVATE KINOVA_NO_KORTEX)
endif()

# TEMPORARY bring-up harness — delete this target with the app once validated.
# joint_torque_check is the hardware validation harness for JointTorqueMode.
# benchmark_grav_comp covers the zero-feedforward case; this covers the thing the
# mode exists for -- a real feedforward via set_torque, and the staleness watchdog
# decaying it back to zero when the commands stop. --dry-run is READ-ONLY.
add_executable(joint_torque_check apps/joint_torque_check.cpp)
target_link_libraries(joint_torque_check PRIVATE kinova_lowlevel Eigen3::Eigen)
target_include_directories(joint_torque_check PRIVATE include)
if(KINOVA_ENABLE_KORTEX)
    target_include_directories(joint_torque_check PRIVATE ${KORTEX_INCLUDE_DIRS})
    target_compile_definitions(joint_torque_check PRIVATE _OS_UNIX)
else()
    target_compile_definitions(joint_torque_check PRIVATE KINOVA_NO_KORTEX)
endif()

# trajectory_run drives a joint-space trajectory on the arm through the non-RT
# TrajectoryExecutor + JointPositionMode + RtExecutor -- the first on-robot
# exercise of the interface execution core. --dry-run is READ-ONLY. The
# divergence guard is disabled here (no live-feedback plumbing yet); safety comes
# from the mode's leash + slow speed cap.
add_executable(trajectory_run apps/trajectory_run.cpp)
target_link_libraries(trajectory_run PRIVATE kinova_lowlevel Eigen3::Eigen)
target_include_directories(trajectory_run PRIVATE include)
if(KINOVA_ENABLE_KORTEX)
    target_include_directories(trajectory_run PRIVATE ${KORTEX_INCLUDE_DIRS})
    target_compile_definitions(trajectory_run PRIVATE _OS_UNIX)
else()
    target_compile_definitions(trajectory_run PRIVATE KINOVA_NO_KORTEX)
endif()

# teleop_socket_server bridges the Python VR-teleop supervisor to
# CartesianImpedanceMode over UDP. Sim build (default) exercises the protocol;
# the real KORTEX path is compiled in but only run against the arm in person.
add_executable(teleop_socket_server apps/teleop_socket_server.cpp)
target_link_libraries(teleop_socket_server PRIVATE kinova_lowlevel Eigen3::Eigen)
target_include_directories(teleop_socket_server PRIVATE include)
if(KINOVA_ENABLE_KORTEX)
    # Real-robot build: KortexTransport is compiled into the library and the
    # KORTEX include dirs / -D_OS_UNIX are needed where the app references the
    # KortexTransport header. The real --ip path is active (no KINOVA_NO_KORTEX).
    target_include_directories(teleop_socket_server PRIVATE ${KORTEX_INCLUDE_DIRS})
    target_compile_definitions(teleop_socket_server PRIVATE _OS_UNIX)
else()
    # SIM-ONLY build (default). KINOVA_NO_KORTEX #ifdef's out the KortexTransport
    # reference so no KORTEX symbols are demanded -- required on the Jetson, where
    # the vendored libKortexApiCpp.a is x86-64 only and would fail to link into an
    # aarch64 executable.
    target_compile_definitions(teleop_socket_server PRIVATE KINOVA_NO_KORTEX)
endif()

# contact_replay replays recorded joint-state CSVs through the contact monitor offline
# (docs/guide/contact-detection.md). No transport, so no KORTEX handling.
add_executable(contact_replay apps/contact_replay.cpp)
target_link_libraries(contact_replay PRIVATE kinova_lowlevel Eigen3::Eigen)
target_include_directories(contact_replay PRIVATE include)

# --- tests --------------------------------------------------------------------
enable_testing()
find_package(GTest REQUIRED)

add_executable(unit_tests
    tests/smoke_test.cpp
    tests/cartesian_types_test.cpp
    tests/joint_types_test.cpp
    tests/dynamics_test.cpp
    tests/momentum_observer_test.cpp
    tests/contact_monitor_test.cpp
    tests/contact_replay_test.cpp
    tests/telemetry_test.cpp
    tests/rt_system_test.cpp
    tests/sim_transport_test.cpp
    tests/gripper_controller_test.cpp
    tests/joint_torque_mode_test.cpp
    tests/float_mode_test.cpp
    tests/command_watchdog_test.cpp
    tests/rt_safety_test.cpp
    tests/rt_executor_miss_test.cpp
    tests/contact_executor_test.cpp
    tests/arm_link_test.cpp
    tests/arm_route_test.cpp
    tests/cartesian_test.cpp
    tests/cartesian_impedance_mode_test.cpp
    tests/diff_ik_test.cpp
    tests/joint_impedance_mode_test.cpp
    tests/joint_position_mode_test.cpp
    tests/joint_velocity_mode_test.cpp
    tests/velocity_reference_test.cpp
    tests/teleop_protocol_test.cpp
    tests/feedback_tap_test.cpp
    tests/rt_executor_test.cpp
    tests/interface/trajectory_executor_test.cpp
    tests/interface/execution_integration_test.cpp
    tests/interface/supervisor_test.cpp
    tests/interface/joint_limits_test.cpp
    tests/interface/joint_limits_supervisor_test.cpp
    tests/interface/arbiter_test.cpp
    tests/interface/streaming_session_test.cpp
    tests/interface/gains_test.cpp
    tests/interface/contact_supervisor_test.cpp)
target_link_libraries(unit_tests PRIVATE GTest::gtest_main Eigen3::Eigen kinova_lowlevel)
target_include_directories(unit_tests PRIVATE include)
if(KINOVA_ENABLE_KORTEX)
    # Drives src/kortex_cyclic.h through the SDK's real RouterClient (no arm).
    target_sources(unit_tests PRIVATE tests/kortex_cyclic_test.cpp)
    target_include_directories(unit_tests PRIVATE src ${KORTEX_INCLUDE_DIRS})
    target_compile_definitions(unit_tests PRIVATE _OS_UNIX)
    target_link_libraries(unit_tests PRIVATE ${KORTEX_LIB} dl)
endif()

# URDF path for tests that load the Gen3 model (used by later tasks).
target_compile_definitions(unit_tests PRIVATE
    URDF_PATH="${CMAKE_SOURCE_DIR}/models/gen3_7dof_2f85.urdf"
    TEST_DATA_DIR="${CMAKE_SOURCE_DIR}/tests/data")

add_test(NAME unit_tests COMMAND unit_tests)
