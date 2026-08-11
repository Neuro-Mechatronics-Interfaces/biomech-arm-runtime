# =============================================================================
# CMakeLists.txt -- Android native target `biomech_android`.
#
# This build is STANDALONE (invoked by the Android Gradle Plugin's
# externalNativeBuild); it deliberately does NOT include the repository's root
# CMakeLists.txt, whose presets/options target the Windows desktop build and
# require CMake 3.24. Here we require only 3.22 (the AGP-pinned CMake) and reuse
# the existing runtime *.cpp sources verbatim from BIOMECH_REPO_ROOT.
#
# It produces two shared libraries packaged into the AAR (arm64-v8a):
#     libmujoco.so          -- MuJoCo 3.2.6, cross-compiled from source
#     libbiomech_android.so  -- the runtime C ABI + JNI bridge, linking MuJoCo
#
# Passed in from Gradle:
#     BIOMECH_REPO_ROOT   absolute path to the repo root (has src/, include/)
#     BIOMECH_MUJOCO_TAG  git tag/commit of MuJoCo to fetch (default 3.2.6)
# =============================================================================
cmake_minimum_required(VERSION 3.22)
project(biomech_android LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_C_STANDARD 11)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

# -----------------------------------------------------------------------------
# 16 KB ELF segment alignment (Google Play / Android 15+ 16 KB-page devices).
# NDK r27 (pinned here) still links arm64-v8a with 4 KB (p_align 0x1000) LOAD
# segments by default; only NDK r28+ makes 16 KB the default. Google Play now
# requires 16 KB alignment, and devices with 16 KB pages fail to load a 4 KB-
# aligned .so. Force p_align = 0x4000 on EVERY shared object this build links.
#
# Set globally BEFORE FetchContent(mujoco) so libmujoco.so inherits it at target
# creation; also applied explicitly to each target below in case MuJoCo's
# MujocoLinkOptions.cmake resets per-target link flags. This is a link-only
# change: no source, ABI, or runtime behavior is affected. libc++_shared.so is
# taken from the NDK (ANDROID_STL=c++_shared) and NDK r26+ already ships it
# 16 KB-aligned, so it needs no repackaging here.
set(CMAKE_SHARED_LINKER_FLAGS
    "${CMAKE_SHARED_LINKER_FLAGS} -Wl,-z,max-page-size=16384")

if(NOT DEFINED BIOMECH_REPO_ROOT)
    message(FATAL_ERROR "BIOMECH_REPO_ROOT not set (pass -DBIOMECH_REPO_ROOT=... from Gradle).")
endif()
if(NOT DEFINED BIOMECH_MUJOCO_TAG)
    set(BIOMECH_MUJOCO_TAG "3.2.6")
endif()
message(STATUS "biomech_android: repo root = ${BIOMECH_REPO_ROOT}")
message(STATUS "biomech_android: MuJoCo tag = ${BIOMECH_MUJOCO_TAG}")

# -----------------------------------------------------------------------------
# MuJoCo 3.2.6 from source (Android arm64-v8a). Desktop / GUI / test / example
# targets are disabled; only the core `mujoco` shared library is built. An
# optional local source dir (BIOMECH_MUJOCO_SOURCE_DIR) skips the network fetch
# and lets a patched fork be used (see patches/mujoco/android/README.md).
# -----------------------------------------------------------------------------
set(MUJOCO_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
set(MUJOCO_BUILD_SIMULATE OFF CACHE BOOL "" FORCE)
set(MUJOCO_BUILD_TESTS    OFF CACHE BOOL "" FORCE)
set(MUJOCO_TEST_PYTHON_UTIL OFF CACHE BOOL "" FORCE)
# AVX/AVX2 are x86-only; on arm64 MuJoCo already guards these, but be explicit.
set(MUJOCO_ENABLE_AVX     OFF CACHE BOOL "" FORCE)
set(MUJOCO_ENABLE_AVX_INTRINSICS OFF CACHE BOOL "" FORCE)

include(FetchContent)
if(DEFINED BIOMECH_MUJOCO_SOURCE_DIR AND EXISTS "${BIOMECH_MUJOCO_SOURCE_DIR}/CMakeLists.txt")
    message(STATUS "biomech_android: using local MuJoCo source ${BIOMECH_MUJOCO_SOURCE_DIR}")
    FetchContent_Declare(mujoco SOURCE_DIR "${BIOMECH_MUJOCO_SOURCE_DIR}")
else()
    FetchContent_Declare(
        mujoco
        GIT_REPOSITORY https://github.com/google-deepmind/mujoco.git
        GIT_TAG        ${BIOMECH_MUJOCO_TAG}
        GIT_SHALLOW    TRUE
        # Android compatibility patches, if any, are applied deterministically here.
        # The directory is empty unless a specific NDK compile error requires a
        # patch (see patches/mujoco/android/README.md); an empty patch list is a
        # no-op so the unpatched 3.2.6 tree is used as-is.
        PATCH_COMMAND  ${CMAKE_COMMAND}
                       -DMUJOCO_SRC=<SOURCE_DIR>
                       -DPATCH_DIR=${BIOMECH_REPO_ROOT}/patches/mujoco/android
                       -P ${CMAKE_CURRENT_SOURCE_DIR}/apply_mujoco_patches.cmake
    )
endif()
FetchContent_MakeAvailable(mujoco)

# MuJoCo exposes either `mujoco` or the alias `mujoco::mujoco`; normalize.
if(NOT TARGET mujoco::mujoco AND TARGET mujoco)
    add_library(mujoco::mujoco ALIAS mujoco)
endif()

# Belt-and-suspenders: force 16 KB alignment on libmujoco.so directly, in case
# MuJoCo's MujocoLinkOptions.cmake overwrote the inherited CMAKE_SHARED_LINKER_FLAGS.
if(TARGET mujoco)
    target_link_options(mujoco PRIVATE "-Wl,-z,max-page-size=16384")
endif()

# Disable interprocedural optimization (LTO) for the shared libraries. MuJoCo's
# MujocoOptions.cmake force-enables CMAKE_INTERPROCEDURAL_OPTIMIZATION for every
# non-Debug config, and CMake's Clang IPO rule links with `-fuse-ld=gold` -- but
# NDK r27 ships only lld, so the Release link fails with
# "invalid linker name in argument '-fuse-ld=gold'". Turning IPO off for the two
# targets that actually link keeps them on lld. (Static deps stay as-is; they only
# archive, never invoke the linker.) Set the global OFF too so biomech_android,
# created below, inherits IPO=OFF.
set(CMAKE_INTERPROCEDURAL_OPTIMIZATION OFF)
if(TARGET mujoco)
    set_target_properties(mujoco PROPERTIES INTERPROCEDURAL_OPTIMIZATION OFF)
endif()

# -----------------------------------------------------------------------------
# The existing runtime, reused verbatim from the repository src/ tree.
# NOTE: windows/hires_clock.cpp compiles its portable (non-_WIN32) path on
# Android -- steady_clock + Android thread-priority; no Win32 code is reached.
# -----------------------------------------------------------------------------
set(SRC ${BIOMECH_REPO_ROOT}/src)
add_library(biomech_android SHARED
    ${SRC}/api/biomech_api.cpp
    ${SRC}/runtime/runtime.cpp
    ${SRC}/runtime/manifest.cpp
    ${SRC}/runtime/model_manifest.cpp
    ${SRC}/runtime/output_profile.cpp
    ${SRC}/simulation/model.cpp
    ${SRC}/simulation/simulator.cpp
    # Inverse-activation static-optimization QP (ABI minor 4): the simulator's
    # inverse solve calls into it, so it must be in the .so.
    ${SRC}/inverse/static_optimization.cpp
    # External kinematic fit kernel (ABI minor 7): the simulator's fit solve calls
    # into it, so it must be in the .so.
    ${SRC}/inverse/kinematic_fit.cpp
    # Computed-muscle-control trajectory kernel (ABI minor 8).
    ${SRC}/inverse/cmc_trajectory.cpp
    ${SRC}/state/state_extractor.cpp
    # Afferent (group-Ia spindle) model + its post-step mjData extractor (ABI
    # minor 3): the runtime now calls into these, so they must be in the .so.
    ${SRC}/afferent/spindle.cpp
    ${SRC}/afferent/afferent_extractor.cpp
    ${SRC}/replay/activation_recording.cpp
    ${SRC}/windows/hires_clock.cpp
    biomech_jni.cpp)

target_include_directories(biomech_android PRIVATE
    ${BIOMECH_REPO_ROOT}/include
    ${SRC})

# Build the C ABI with default visibility (JNI + Kotlin need the exports); the
# desktop build hides symbols, but on Android the .so IS the delivered surface.
target_compile_definitions(biomech_android PRIVATE BIOMECH_BUILD_DLL)

find_library(ANDROID_LOG_LIB log)
target_link_libraries(biomech_android PRIVATE mujoco::mujoco ${ANDROID_LOG_LIB})

# Force 16 KB alignment on libbiomech_android.so directly (see the global
# CMAKE_SHARED_LINKER_FLAGS note above). target_link_options APPENDS, so this
# coexists with the LINK_FLAGS_RELEASE strip flags set below.
target_link_options(biomech_android PRIVATE "-Wl,-z,max-page-size=16384")

# Strip release .so of unneeded symbols to keep the AAR small (JNI_OnLoad and the
# RegisterNatives entry points are kept because they are referenced by the JVM).
set_target_properties(biomech_android PROPERTIES
    LINK_FLAGS_RELEASE "-Wl,--gc-sections -Wl,--exclude-libs,ALL")
