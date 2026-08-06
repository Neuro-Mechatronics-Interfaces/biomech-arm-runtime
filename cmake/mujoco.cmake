# mujoco.cmake -- provide the imported target `mujoco::mujoco`.
#
# Two modes, selected by BIOMECH_MUJOCO_FROM_SOURCE:
#   OFF: locate the official prebuilt release fetched into vendor/mujoco by
#        tools/bootstrap/fetch_mujoco.ps1. Expected layout (as published):
#            vendor/mujoco/include/mujoco/mujoco.h
#            vendor/mujoco/lib/mujoco.lib
#            vendor/mujoco/bin/mujoco.dll
#   ON:  add_subdirectory the vendored source tree at vendor/mujoco (a git
#        submodule pinned to a release tag) and alias its `mujoco` target.

if(TARGET mujoco::mujoco)
    return()
endif()

set(BIOMECH_MUJOCO_ROOT "${CMAKE_SOURCE_DIR}/vendor/mujoco" CACHE PATH
    "Root of the vendored MuJoCo (prebuilt release dir or source checkout)")

if(BIOMECH_MUJOCO_FROM_SOURCE)
    if(NOT EXISTS "${BIOMECH_MUJOCO_ROOT}/CMakeLists.txt")
        message(FATAL_ERROR
            "BIOMECH_MUJOCO_FROM_SOURCE=ON but no MuJoCo source at "
            "${BIOMECH_MUJOCO_ROOT}. Add it as a submodule pinned to a release "
            "tag (see versions.lock / docs/toolchain.md).")
    endif()
    # MuJoCo's own CMake builds a `mujoco` target; keep its extras off.
    set(MUJOCO_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
    set(MUJOCO_BUILD_SIMULATE OFF CACHE BOOL "" FORCE)
    set(MUJOCO_BUILD_TESTS    OFF CACHE BOOL "" FORCE)
    add_subdirectory("${BIOMECH_MUJOCO_ROOT}" mujoco_build EXCLUDE_FROM_ALL)
    if(NOT TARGET mujoco::mujoco)
        add_library(mujoco::mujoco ALIAS mujoco)
    endif()
    # In source mode the DLL is produced by MuJoCo's own build; consumers link
    # it directly, so runtime copying is a no-op.
    function(biomech_copy_mujoco_runtime target)
    endfunction()
    message(STATUS "MuJoCo: building from source at ${BIOMECH_MUJOCO_ROOT}")
    return()
endif()

# ---- Prebuilt mode -------------------------------------------------------
find_path(MUJOCO_INCLUDE_DIR
    NAMES mujoco/mujoco.h
    PATHS "${BIOMECH_MUJOCO_ROOT}/include"
    NO_DEFAULT_PATH)

find_library(MUJOCO_IMPLIB
    NAMES mujoco
    PATHS "${BIOMECH_MUJOCO_ROOT}/lib" "${BIOMECH_MUJOCO_ROOT}/bin"
    NO_DEFAULT_PATH)

# The runtime DLL to copy next to executables.
find_file(MUJOCO_RUNTIME_DLL
    NAMES mujoco.dll
    PATHS "${BIOMECH_MUJOCO_ROOT}/bin" "${BIOMECH_MUJOCO_ROOT}/lib"
    NO_DEFAULT_PATH)

if(NOT MUJOCO_INCLUDE_DIR OR NOT MUJOCO_IMPLIB)
    message(FATAL_ERROR
        "Prebuilt MuJoCo not found under ${BIOMECH_MUJOCO_ROOT}. Run "
        "tools/bootstrap/fetch_mujoco.ps1 first, or pass "
        "-DBIOMECH_MUJOCO_ROOT=<dir>. (include=${MUJOCO_INCLUDE_DIR}, "
        "lib=${MUJOCO_IMPLIB})")
endif()

add_library(mujoco::mujoco SHARED IMPORTED GLOBAL)
set_target_properties(mujoco::mujoco PROPERTIES
    IMPORTED_IMPLIB "${MUJOCO_IMPLIB}"
    INTERFACE_INCLUDE_DIRECTORIES "${MUJOCO_INCLUDE_DIR}")
if(MUJOCO_RUNTIME_DLL)
    set_target_properties(mujoco::mujoco PROPERTIES
        IMPORTED_LOCATION "${MUJOCO_RUNTIME_DLL}")
endif()

# Cache the DLL path so targets can copy it beside their executables.
set(BIOMECH_MUJOCO_RUNTIME_DLL "${MUJOCO_RUNTIME_DLL}" CACHE FILEPATH "" FORCE)

message(STATUS "MuJoCo: prebuilt")
message(STATUS "  include: ${MUJOCO_INCLUDE_DIR}")
message(STATUS "  implib : ${MUJOCO_IMPLIB}")
message(STATUS "  dll    : ${MUJOCO_RUNTIME_DLL}")

# Helper: copy mujoco.dll next to a target's output after build.
function(biomech_copy_mujoco_runtime target)
    if(BIOMECH_MUJOCO_RUNTIME_DLL)
        add_custom_command(TARGET ${target} POST_BUILD
            COMMAND ${CMAKE_COMMAND} -E copy_if_different
                    "${BIOMECH_MUJOCO_RUNTIME_DLL}" "$<TARGET_FILE_DIR:${target}>"
            VERBATIM)
    endif()
endfunction()
