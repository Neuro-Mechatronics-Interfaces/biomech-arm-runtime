# Native MuJoCo validator/introspector for the model packager. Compiles the
# shared manifest routine directly (rather than going through the biomech DLL,
# whose symbols are hidden) and links the pinned MuJoCo.
add_executable(model_probe
    main.cpp
    ${CMAKE_SOURCE_DIR}/src/runtime/model_manifest.cpp)

target_include_directories(model_probe PRIVATE ${CMAKE_SOURCE_DIR}/src)
target_link_libraries(model_probe PRIVATE mujoco::mujoco)
biomech_copy_mujoco_runtime(model_probe)

# biomech_physcheck -- native lockstep biomechanical validator (Phase 3E/3F):
# activation-channel report + active muscle/joint/co-contraction/passive/limit/
# save-restore tests. Standalone MuJoCo driver (no biomech DLL, no threading).
add_executable(biomech_physcheck physcheck.cpp)
target_include_directories(biomech_physcheck PRIVATE ${CMAKE_SOURCE_DIR}/src)
target_link_libraries(biomech_physcheck PRIVATE mujoco::mujoco)
biomech_copy_mujoco_runtime(biomech_physcheck)
