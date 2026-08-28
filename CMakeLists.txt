cmake_minimum_required(VERSION 3.24)

project(biomech_arm_runtime
    VERSION 0.9.0
    DESCRIPTION "Native soft-real-time biomechanical arm runtime around MuJoCo"
    LANGUAGES C CXX)

# ---------------------------------------------------------------------------
# Global settings
# ---------------------------------------------------------------------------
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_C_STANDARD 11)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "" FORCE)
endif()

# Co-locate all executables and shared libraries so biomech.dll, mujoco.dll, and
# the apps live in one directory at runtime.
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin")
set(CMAKE_LIBRARY_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin")

list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/cmake")

# ---------------------------------------------------------------------------
# Options
# ---------------------------------------------------------------------------
# OFF -> link the official prebuilt mujoco.dll/mujoco.lib (windows-prebuilt-release).
# ON  -> configure & build the vendored MuJoCo source tree (windows-source-release).
option(BIOMECH_MUJOCO_FROM_SOURCE "Build vendored MuJoCo source instead of using prebuilt binaries" OFF)
option(BIOMECH_BUILD_APPS  "Build server/viewer/benchmark apps" ON)
option(BIOMECH_BUILD_TESTS "Build unit/integration tests"       ON)
option(BIOMECH_BUILD_VIEWER "Build the native GLFW viewer app (needs GLFW)" OFF)
# CI gate that needs no MuJoCo: builds only the header-only transport tests.
option(BIOMECH_TRANSPORT_TESTS_ONLY "Build only the MuJoCo-free transport tests" OFF)

if(BIOMECH_TRANSPORT_TESTS_ONLY)
    enable_testing()
    add_subdirectory(tests)
    return()
endif()

# ---------------------------------------------------------------------------
# MuJoCo (defines the imported target `mujoco::mujoco`)
# ---------------------------------------------------------------------------
include(mujoco)

# GLFW is only needed for the optional native viewer; fetch/find it lazily so a
# headless build never requires GLFW or OpenGL development files.
if(BIOMECH_BUILD_VIEWER)
    include(glfw)
endif()

# ---------------------------------------------------------------------------
# Targets
# ---------------------------------------------------------------------------
add_subdirectory(src)

# Native model-packager validator (tools/model_probe). Built with the runtime so
# the packaging pipeline can validate against the exact pinned MuJoCo.
add_subdirectory(tools/model_probe)
add_subdirectory(tools/urdf_exporter)

if(BIOMECH_BUILD_APPS)
    add_subdirectory(apps)
endif()

if(BIOMECH_BUILD_TESTS)
    enable_testing()
    add_subdirectory(tests)
endif()

message(STATUS "biomech-arm-runtime ${PROJECT_VERSION}")
message(STATUS "  MuJoCo from source : ${BIOMECH_MUJOCO_FROM_SOURCE}")
message(STATUS "  Build apps         : ${BIOMECH_BUILD_APPS}")
message(STATUS "  Build tests        : ${BIOMECH_BUILD_TESTS}")
message(STATUS "  Build viewer       : ${BIOMECH_BUILD_VIEWER}")
