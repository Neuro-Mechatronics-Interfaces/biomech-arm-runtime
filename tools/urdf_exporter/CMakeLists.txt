# Native exporter: uses the same MuJoCo target and version as model_probe.
add_executable(biomech_urdf_exporter urdf_exporter.cpp)
target_link_libraries(biomech_urdf_exporter PRIVATE mujoco::mujoco)
target_compile_features(biomech_urdf_exporter PRIVATE cxx_std_20)
biomech_copy_mujoco_runtime(biomech_urdf_exporter)

# Host-native process used by the MATLAB MEX gateway. Keeping this executable
# outside MATLAB avoids conflicts between MATLAB's CRT and MuJoCo's runtime.
add_executable(biomech_matlab_worker matlab/biomech_matlab_worker.cpp)
target_include_directories(biomech_matlab_worker PRIVATE ${CMAKE_SOURCE_DIR}/include)
target_link_libraries(biomech_matlab_worker PRIVATE biomech::biomech)
target_compile_features(biomech_matlab_worker PRIVATE cxx_std_20)
biomech_copy_mujoco_runtime(biomech_matlab_worker)
