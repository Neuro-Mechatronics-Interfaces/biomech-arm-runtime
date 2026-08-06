# The core runtime library: exports the C ABI from include/biomech/biomech_api.h.
add_library(biomech SHARED
    api/biomech_api.cpp
    runtime/runtime.cpp
    runtime/manifest.cpp
    runtime/model_manifest.cpp
    simulation/model.cpp
    simulation/simulator.cpp
    state/state_extractor.cpp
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

install(TARGETS biomech
    RUNTIME DESTINATION bin
    LIBRARY DESTINATION lib
    ARCHIVE DESTINATION lib)
install(DIRECTORY ${CMAKE_SOURCE_DIR}/include/ DESTINATION include)
