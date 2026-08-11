# Transport tests are header-only (no MuJoCo), so they build and run in CI even
# before MuJoCo is vendored.
add_executable(test_transport transport/test_transport.cpp)
target_include_directories(test_transport PRIVATE
    ${CMAKE_SOURCE_DIR}/src
    ${CMAKE_SOURCE_DIR}/include)
add_test(NAME transport COMMAND test_transport)

# Substep-scheduler timing policy (Phase 3G). Header-only (no MuJoCo), so it also
# runs in the MuJoCo-free CI gate alongside the transport tests.
add_executable(test_substep_scheduler physics/test_substep_scheduler.cpp)
target_include_directories(test_substep_scheduler PRIVATE
    ${CMAKE_SOURCE_DIR}/src
    ${CMAKE_SOURCE_DIR}/include)
add_test(NAME substep_scheduler COMMAND test_substep_scheduler)

# --- MuJoCo-free milestone modules (recording format, interpolation, output
# profiles). Each compiles its required source directly into the test exe, so all
# three build and run in the MuJoCo-free CI gate as well as the full build. -------

# Activation recording format: round-trip, integrity/CRC, truncation, and
# identity-mismatch rejection (Part F/H).
add_executable(test_activation_recording
    replay/test_activation_recording.cpp
    ${CMAKE_SOURCE_DIR}/src/replay/activation_recording.cpp)
target_include_directories(test_activation_recording PRIVATE
    ${CMAKE_SOURCE_DIR}/src ${CMAKE_SOURCE_DIR}/include)
add_test(NAME activation_recording COMMAND test_activation_recording)

# Render interpolation: scalar linear + quaternion slerp + fraction planner (Part C).
add_executable(test_interpolate
    render/test_interpolate.cpp
    ${CMAKE_SOURCE_DIR}/src/render/interpolate.cpp)
target_include_directories(test_interpolate PRIVATE
    ${CMAKE_SOURCE_DIR}/src ${CMAKE_SOURCE_DIR}/include)
add_test(NAME interpolate COMMAND test_interpolate)

# Curated output subsets: manifest parse + index-once resolution + subset copy (Part I).
add_executable(test_output_profile
    runtime/test_output_profile.cpp
    ${CMAKE_SOURCE_DIR}/src/runtime/output_profile.cpp)
target_include_directories(test_output_profile PRIVATE
    ${CMAKE_SOURCE_DIR}/src ${CMAKE_SOURCE_DIR}/include)
add_test(NAME output_profile COMMAND test_output_profile)

# Spindle (group-Ia) afferent firing model: Prochazka & Gorassini (1998) power-law
# velocity + length + fusimotor terms. Pure math (no MuJoCo), so it runs in the
# MuJoCo-free CI gate alongside the transport and substep-scheduler tests.
add_executable(test_spindle
    afferent/test_spindle.cpp
    ${CMAKE_SOURCE_DIR}/src/afferent/spindle.cpp)
target_include_directories(test_spindle PRIVATE
    ${CMAKE_SOURCE_DIR}/src ${CMAKE_SOURCE_DIR}/include)
add_test(NAME spindle COMMAND test_spindle)

# Inverse-activation static-optimization QP (ABI minor 4): the muscle-redundancy
# resolver behind bio_inverse_activation. Pure math (no MuJoCo) -- the mj_inverse
# + moment-arm assembly needs a MuJoCo build to verify, but the solver kernel is
# tested here on synthetic moment/gain matrices (feasible / redundant / weighted /
# bounds / infeasible), in the MuJoCo-free CI gate.
add_executable(test_static_optimization
    inverse/test_static_optimization.cpp
    ${CMAKE_SOURCE_DIR}/src/inverse/static_optimization.cpp)
target_include_directories(test_static_optimization PRIVATE
    ${CMAKE_SOURCE_DIR}/src ${CMAKE_SOURCE_DIR}/include)
add_test(NAME static_optimization COMMAND test_static_optimization)

# External kinematic-fit kernel (ABI minor 7): the pure pinhole-projection +
# damped Gauss-Newton step behind bio_fit_observations. Pure math (no MuJoCo) --
# the mj_jacSite/mj_jac assembly + joint-limit projection need a MuJoCo build to
# verify (test_kinematic_fit_abi below), but the kernel is tested here on synthetic
# world/image points in the MuJoCo-free CI gate.
add_executable(test_kinematic_fit
    inverse/test_kinematic_fit.cpp
    ${CMAKE_SOURCE_DIR}/src/inverse/kinematic_fit.cpp)
target_include_directories(test_kinematic_fit PRIVATE
    ${CMAKE_SOURCE_DIR}/src ${CMAKE_SOURCE_DIR}/include)
add_test(NAME kinematic_fit COMMAND test_kinematic_fit)

# Computed-muscle-control trajectory kernel (ABI minor 8): non-uniform local-
# polynomial differentiation must retain deceleration, runtime speed-minimum
# segmentation must split two minimum-jerk lobes, and the tracking law is signed.
add_executable(test_cmc_trajectory
    inverse/test_cmc_trajectory.cpp
    ${CMAKE_SOURCE_DIR}/src/inverse/cmc_trajectory.cpp)
target_include_directories(test_cmc_trajectory PRIVATE
    ${CMAKE_SOURCE_DIR}/src ${CMAKE_SOURCE_DIR}/include)
add_test(NAME cmc_trajectory COMMAND test_cmc_trajectory)

# Active biomechanical regression (Phase 3F): run the native lockstep physcheck
# on a packaged model when it is present (packaged models are gitignored and
# regenerated, so this is conditional rather than a hard dependency). Verified
# sign: BIClong flexes r_elbow_flex (+angle); all 14 checks must pass.
set(_elbow_xml ${CMAKE_SOURCE_DIR}/models/packaged/myoElbow/model/model.xml)
if(EXISTS ${_elbow_xml})
    add_test(NAME physcheck_myoElbow
             COMMAND biomech_physcheck ${_elbow_xml}
                     --agonist BIClong --antagonist TRIlong --joint r_elbow_flex)
endif()

# Real-model deterministic replay regression (Part H): record a short pulse to a
# .bactr file, then replay it twice in lockstep and require bit-exact agreement.
# Conditional on the myoElbow package being present (packages are gitignored and
# regenerated) and on biomech_replay having been built (full, non-CI-gate build).
set(_elbow_pkg ${CMAKE_SOURCE_DIR}/models/packaged/myoElbow)
if(EXISTS ${_elbow_xml} AND BIOMECH_BUILD_APPS AND NOT BIOMECH_TRANSPORT_TESTS_ONLY)
    add_test(NAME replay_record_myoElbow
             COMMAND biomech_replay --model-package ${_elbow_pkg}
                     --record ${CMAKE_CURRENT_BINARY_DIR}/myoElbow_pulse.bactr
                     --lockstep --frames 200 --excite 0.3 --pulse-frames 60)
    add_test(NAME replay_lockstep_myoElbow
             COMMAND biomech_replay --model-package ${_elbow_pkg}
                     --replay ${CMAKE_CURRENT_BINARY_DIR}/myoElbow_pulse.bactr
                     --lockstep --compare --tol 0.0)
    # The replay test depends on the recording produced by the record test.
    set_tests_properties(replay_lockstep_myoElbow PROPERTIES DEPENDS replay_record_myoElbow)
endif()

# Per-body world poses + render mesh geometry export (ABI minor 6). Exercises the
# full C ABI (bio_poll_state.body_pose + bio_get_mesh_geometry) against a real
# packaged model with per-bone meshes. Conditional on the myoHand package (packages
# are gitignored / regenerated) and a non-transport-only build with the library.
set(_hand_xml ${CMAKE_SOURCE_DIR}/models/packaged/myoHand/model/model.xml)
if(EXISTS ${_hand_xml} AND NOT BIOMECH_TRANSPORT_TESTS_ONLY)
    add_executable(test_mesh_and_body_pose api/test_mesh_and_body_pose.cpp)
    target_include_directories(test_mesh_and_body_pose PRIVATE
        ${CMAKE_SOURCE_DIR}/src ${CMAKE_SOURCE_DIR}/include)
    target_link_libraries(test_mesh_and_body_pose PRIVATE biomech::biomech)
    biomech_copy_mujoco_runtime(test_mesh_and_body_pose)
    add_test(NAME mesh_and_body_pose COMMAND test_mesh_and_body_pose ${_hand_xml})
endif()

# External kinematic fit end-to-end (ABI minor 7): exercises the full C ABI
# (bio_fit_observations / bio_apply_fit_candidate) against a real packaged model --
# wired to myoElbow, whose r_elbow_flex is a limited hinge, so the joint-limit
# reject/clamp path is covered. Conditional on the myoElbow package (packages are
# gitignored / regenerated) and a non-transport-only build with the library.
set(_elbow_xml_fit ${CMAKE_SOURCE_DIR}/models/packaged/myoElbow/model/model.xml)
if(EXISTS ${_elbow_xml_fit} AND NOT BIOMECH_TRANSPORT_TESTS_ONLY)
    add_executable(test_kinematic_fit_abi api/test_kinematic_fit_abi.cpp)
    target_include_directories(test_kinematic_fit_abi PRIVATE
        ${CMAKE_SOURCE_DIR}/src ${CMAKE_SOURCE_DIR}/include)
    target_link_libraries(test_kinematic_fit_abi PRIVATE biomech::biomech)
    biomech_copy_mujoco_runtime(test_kinematic_fit_abi)
    add_test(NAME kinematic_fit_abi COMMAND test_kinematic_fit_abi ${_elbow_xml_fit})

    # Buffered CMC activation trajectory (ABI minor 8): known triphasic drive,
    # antagonist braking recovery, forward replay, segmentation/timeline, scratch
    # isolation, generation provenance, and malformed-input behavior.
    add_executable(test_cmc_trajectory_abi api/test_cmc_trajectory_abi.cpp)
    target_include_directories(test_cmc_trajectory_abi PRIVATE
        ${CMAKE_SOURCE_DIR}/src ${CMAKE_SOURCE_DIR}/include)
    target_link_libraries(test_cmc_trajectory_abi PRIVATE biomech::biomech)
    biomech_copy_mujoco_runtime(test_cmc_trajectory_abi)
    add_test(NAME cmc_trajectory_abi COMMAND test_cmc_trajectory_abi ${_elbow_xml_fit})
endif()

# Additional test groups (api/physics/performance/replay) that exercise the full
# runtime require a packaged model and the biomech library; they are added here
# as they come online.
