# apply_mujoco_patches.cmake -- deterministically apply any Android-specific
# MuJoCo patches to the FetchContent source tree.
#
# Invoked as the FetchContent PATCH_COMMAND with:
#   -DMUJOCO_SRC=<fetched source dir>
#   -DPATCH_DIR=<repo>/patches/mujoco/android
#
# Contract:
#   * If PATCH_DIR contains *.patch files, apply each in sorted (deterministic)
#     order with `git apply` inside MUJOCO_SRC.
#   * Applying is idempotent: an already-applied patch (git apply --reverse --check
#     succeeds) is skipped, so re-configuring a warm build tree does not fail.
#   * No patch files => no-op => the unpatched pinned MuJoCo is used as-is.
#
# This keeps patches small, explained (each .patch carries a header comment), and
# scoped to Android without ever editing a global MuJoCo install or the Windows
# build.
file(GLOB _patches "${PATCH_DIR}/*.patch")
list(SORT _patches)
if(NOT _patches)
    message(STATUS "MuJoCo Android patches: none (${PATCH_DIR})")
    return()
endif()

find_program(GIT_EXECUTABLE git REQUIRED)
foreach(_p ${_patches})
    # Skip if already applied (reverse-check succeeds) to stay idempotent.
    execute_process(
        COMMAND ${GIT_EXECUTABLE} apply --reverse --check "${_p}"
        WORKING_DIRECTORY "${MUJOCO_SRC}"
        RESULT_VARIABLE _already
        OUTPUT_QUIET ERROR_QUIET)
    if(_already EQUAL 0)
        message(STATUS "MuJoCo Android patch already applied: ${_p}")
        continue()
    endif()
    message(STATUS "Applying MuJoCo Android patch: ${_p}")
    execute_process(
        COMMAND ${GIT_EXECUTABLE} apply --whitespace=nowarn "${_p}"
        WORKING_DIRECTORY "${MUJOCO_SRC}"
        RESULT_VARIABLE _rc)
    if(NOT _rc EQUAL 0)
        message(FATAL_ERROR "Failed to apply MuJoCo Android patch ${_p} (rc=${_rc})")
    endif()
endforeach()
