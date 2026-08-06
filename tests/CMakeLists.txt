# Transport tests are header-only (no MuJoCo), so they build and run in CI even
# before MuJoCo is vendored.
add_executable(test_transport transport/test_transport.cpp)
target_include_directories(test_transport PRIVATE
    ${CMAKE_SOURCE_DIR}/src
    ${CMAKE_SOURCE_DIR}/include)
add_test(NAME transport COMMAND test_transport)

# Additional test groups (api/physics/performance/replay) that exercise the full
# runtime require a packaged model and the biomech library; they are added here
# as they come online. Example scaffold (disabled until a model is packaged):
#
#   add_executable(test_api api/test_lifecycle.cpp)
#   target_link_libraries(test_api PRIVATE biomech::biomech)
#   biomech_copy_mujoco_runtime(test_api)
#   add_test(NAME api COMMAND test_api ${CMAKE_SOURCE_DIR}/models/packaged/myoElbow/model.xml)
