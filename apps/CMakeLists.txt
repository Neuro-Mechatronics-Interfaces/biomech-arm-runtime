add_executable(biomech_server biomech_server/main.cpp)
target_include_directories(biomech_server PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(biomech_server PRIVATE biomech::biomech)
biomech_copy_mujoco_runtime(biomech_server)

add_executable(biomech_benchmark benchmark/main.cpp)
target_include_directories(biomech_benchmark PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(biomech_benchmark PRIVATE biomech::biomech)
biomech_copy_mujoco_runtime(biomech_benchmark)

# Deterministic recording + lockstep/real-time replay driver. Uses only the C ABI
# plus the MuJoCo-free biomech_portable helpers (recording format); no window
# system, so it is part of the default (headless) build.
add_executable(biomech_replay biomech_replay/main.cpp)
target_include_directories(biomech_replay PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(biomech_replay PRIVATE biomech::biomech biomech::portable)
biomech_copy_mujoco_runtime(biomech_replay)

# The native GLFW/OpenGL viewer (Phase 6). Off by default because it needs GLFW.
# When enabled it links the C ABI (for the runtime), MuJoCo's mjv_/mjr_ API (for
# rendering the visualization-only mjData), GLFW, and the portable helpers
# (interpolation + recording replay source).
if(BIOMECH_BUILD_VIEWER)
    add_executable(biomech_viewer biomech_viewer/main.cpp)
    target_include_directories(biomech_viewer PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
    target_link_libraries(biomech_viewer PRIVATE
        biomech::biomech biomech::portable mujoco::mujoco glfw)
    biomech_copy_mujoco_runtime(biomech_viewer)
endif()
