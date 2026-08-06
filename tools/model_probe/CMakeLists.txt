# Native MuJoCo validator/introspector for the model packager. Compiles the
# shared manifest routine directly (rather than going through the biomech DLL,
# whose symbols are hidden) and links the pinned MuJoCo.
add_executable(model_probe
    main.cpp
    ${CMAKE_SOURCE_DIR}/src/runtime/model_manifest.cpp)

target_include_directories(model_probe PRIVATE ${CMAKE_SOURCE_DIR}/src)
target_link_libraries(model_probe PRIVATE mujoco::mujoco)
biomech_copy_mujoco_runtime(model_probe)
