add_executable(biomech_server biomech_server/main.cpp)
target_include_directories(biomech_server PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(biomech_server PRIVATE biomech::biomech)
biomech_copy_mujoco_runtime(biomech_server)

add_executable(biomech_benchmark benchmark/main.cpp)
target_include_directories(biomech_benchmark PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(biomech_benchmark PRIVATE biomech::biomech)
biomech_copy_mujoco_runtime(biomech_benchmark)

# The native GLFW/OpenGL viewer (Phase 6). Off by default because it needs GLFW;
# the body is a stub until GLFW is wired in.
if(BIOMECH_BUILD_VIEWER)
    add_executable(biomech_viewer biomech_viewer/main.cpp)
    target_link_libraries(biomech_viewer PRIVATE biomech::biomech mujoco::mujoco)
    biomech_copy_mujoco_runtime(biomech_viewer)
endif()
