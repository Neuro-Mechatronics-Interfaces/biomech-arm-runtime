# The core runtime library: exports the C ABI from include/biomech/biomech_api.h.
add_library(biomech SHARED
    api/biomech_api.cpp
    runtime/runtime.cpp
    runtime/manifest.cpp
    runtime/model_manifest.cpp
    simulation/model.cpp
    simulation/simulator.cpp
    # Inverse activation (ABI minor 4): the pure static-optimization QP that the
    # simulator calls after mj_inverse. MuJoCo-free itself, so it is also in
    # biomech_portable and has a standalone MuJoCo-free unit test.
    inverse/static_optimization.cpp
    # External kinematic fit (ABI minor 7): the pure least-squares / pinhole-
    # projection kernel behind bio_fit_observations. MuJoCo-free, so it is also in
    # biomech_portable and has a standalone MuJoCo-free unit test.
    inverse/kinematic_fit.cpp
    # Computed-muscle-control trajectory signal kernel (ABI minor 8): local-
    # polynomial differentiation, sub-movement extraction, and tracking law.
    inverse/cmc_trajectory.cpp
    state/state_extractor.cpp
    # Afferent (group-Ia spindle) model + its post-step mjData extractor. The pure-
    # math spindle.cpp is now compiled into the core lib (the runtime calls it via
    # the extractor); it remains in biomech_portable for the MuJoCo-free unit test.
    afferent/spindle.cpp
    afferent/afferent_extractor.cpp
    windows/hires_clock.cpp)

add_library(biomech::biomech ALIAS biomech)

target_include_directories(biomech
    PUBLIC  $<BUILD_INTERFACE:${CMAKE_SOURCE_DIR}/include>
            $<INSTALL_INTERFACE:include>
    PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})

target_link_libraries(biomech PRIVATE mujoco::mujoco)

# Export/import decoration for the C ABI.
target_compile_definitions(biomech PRIVATE BIOMECH_BUILD_DLL)
target_compile_definitions(biomech INTERFACE BIOMECH_USE_DLL)

set_target_properties(biomech PROPERTIES
    CXX_VISIBILITY_PRESET hidden
    VISIBILITY_INLINES_HIDDEN ON
    WINDOWS_EXPORT_ALL_SYMBOLS OFF)

# Copy mujoco.dll next to the biomech.dll (prebuilt mode only; no-op otherwise).
biomech_copy_mujoco_runtime(biomech)

# ---------------------------------------------------------------------------
# biomech_portable -- MuJoCo-free helpers shared by the apps (replay, viewer):
# the activation recording format, render-state interpolation, and the curated
# output-profile resolver. Static so the apps link it directly; it has no window-
# system or MuJoCo dependency, so it also compiles in the MuJoCo-free CI gate.
# ---------------------------------------------------------------------------
add_library(biomech_portable STATIC
    afferent/spindle.cpp
    inverse/static_optimization.cpp
    inverse/kinematic_fit.cpp
    inverse/cmc_trajectory.cpp
    replay/activation_recording.cpp
    render/interpolate.cpp
    runtime/output_profile.cpp)
add_library(biomech::portable ALIAS biomech_portable)
target_include_directories(biomech_portable PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${CMAKE_SOURCE_DIR}/include)

install(TARGETS biomech
    RUNTIME DESTINATION bin
    LIBRARY DESTINATION lib
    ARCHIVE DESTINATION lib)
install(DIRECTORY ${CMAKE_SOURCE_DIR}/include/ DESTINATION include)
