function tests = test_biomech_control_plane
%TEST_BIOMECH_CONTROL_PLANE Validate serialized low-rate MEX operations.

tests = functiontests(localfunctions);
end

function testControlPlane(~)
here = fileparts(mfilename('fullpath'));
repoRoot = fileparts(fileparts(fileparts(here)));
modelXml = fullfile(repoRoot, 'models', 'packaged', 'myoHand', 'model', 'model.xml');
workerExe = fullfile(repoRoot, 'build', 'windows-prebuilt-release-msvc', 'bin', 'biomech_matlab_worker.exe');
assert(isfile(modelXml), 'test_biomech_control_plane:model', 'Missing packaged myoHand model.');
assert(isfile(workerExe), 'test_biomech_control_plane:worker', 'Missing biomech_matlab_worker.exe.');
addpath(here);

handle = biomech_mex('load', modelXml, false, workerExe);
cleanup = onCleanup(@() biomech_mex('destroy', handle));
manifest = jsondecode(biomech_mex('manifest', handle));
disp(manifest.counts); 
caps = biomech_mex('capabilities', handle);
disp(caps);
assert(caps.nq == manifest.counts.nq && caps.nv == manifest.counts.nv && caps.nu == manifest.counts.nu, ...
    'test_biomech_control_plane:capabilities', 'Worker dimensions do not match its manifest.');

% The handle-less 'abi' op advertises the worker's built-in ABI so MexSession
% can negotiate a real minor before the first load. It must agree with the
% per-handle capabilities and expose the wrapper's expected major (0).
abi = biomech_mex('abi', workerExe);
assert(isstruct(abi) && isfield(abi, 'major') && isfield(abi, 'minor'), ...
    'test_biomech_control_plane:abi', 'abi op must return a {major, minor} struct.');
assert(abi.major == 0 && abi.minor == caps.abi_minor, ...
    'test_biomech_control_plane:abi', 'abi op minor must match the loaded worker capabilities.');
assert(caps.set_gravity && caps.inverse_activation && caps.generalized_force, ...
    'test_biomech_control_plane:capabilities', 'Expected control-plane capabilities are unavailable.');

assert(biomech_mex('set_gravity', handle, [0 0 -9.81]) == 0, ...
    'test_biomech_control_plane:gravity', 'set_gravity failed.');
u = zeros(1, caps.nu, 'single');
biomech_mex('submit', handle, uint64(1), int64(1), u);
biomech_mex('step', handle, uint64(1));
state = biomech_mex('state', handle);

[activation, status] = biomech_mex('inverse_activation', handle, state.qpos, [], []);
assert(ismember(status, [0 -12]) && numel(activation) == caps.nu, ...
    'test_biomech_control_plane:inverse', 'Inverse activation did not preserve the native result shape/status.');
[activation, status] = biomech_mex('solve_activation_for_generalized_force', handle, state.qpos, zeros(1, caps.nv));
assert(ismember(status, [0 -12]) && numel(activation) == caps.nu, ...
    'test_biomech_control_plane:force', 'Generalized-force activation did not preserve the native result shape/status.');

if caps.evaluate_pose
    pose = biomech_mex('evaluate_pose', handle, state.qpos);
    assert(size(pose.site_pose, 1) == 7 && size(pose.body_pose, 1) == 7, ...
        'test_biomech_control_plane:pose', 'evaluate_pose did not return 7-value world poses.');
end

if caps.cmc_trajectory
    qposFrames = repmat(state.qpos, 3, 1);
    [cmc, status] = biomech_mex('solve_cmc_trajectory', handle, qposFrames, [1e7 2e7 3e7]);
    assert(ismember(status, [0 -12]) && isequal(size(cmc.activation), [caps.nu 3]) && ...
        isequal(cmc.frame_time_ns, int64([1e7 2e7 3e7])), ...
        'test_biomech_control_plane:cmc', 'CMC result did not preserve dimensions or timestamps.');
end

if caps.kinematic_fit
    bad = struct('space', 'world_3d', 'capture_time_ns', 1, 'target_type', 0, ...
        'target_id', 0, 'point', [NaN 0 0], 'confidence', 1);
    failed = false;
    try
        biomech_mex('fit_observations', handle, bad);
    catch err
        failed = strcmp(err.identifier, 'biomech_mex:worker_status');
    end
    assert(failed, 'test_biomech_control_plane:fit', 'Malformed fit observations must be rejected.');
end

fprintf('MEX control-plane test passed: ABI minor %d, nq=%d, nv=%d, nu=%d.\n', ...
    caps.abi_minor, caps.nq, caps.nv, caps.nu);
end
