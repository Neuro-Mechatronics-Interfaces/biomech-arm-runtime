function tests = test_biomech_control_plane
%TEST_BIOMECH_CONTROL_PLANE Validate serialized low-rate MEX operations.
%
%   Covers the worker capability handshake and the whole control plane, and
%   adds a positive kinematic-fit regression: an identity fit whose targets are
%   the model's own current site/body world poses must match every observation,
%   converge, drive the residual to near zero, preserve capture timestamps and
%   model generation, and leave the live simulation state unchanged (fits are
%   candidate-only). Multi-point SITE and BODY batches, invalid target ids and
%   types, and image-camera metadata are exercised alongside the malformed-fit
%   rejection. testStagedBundleProvenance additionally validates the
%   checked-in/staged lockstep bundle (matched artifact hashes + a live fit).

tests = functiontests(localfunctions);
end

% ---------------------------------------------------------------------------
% Shared fixture: load the packaged myoHand model through the built worker.
% ---------------------------------------------------------------------------
function setupOnce(testCase)
here = fileparts(mfilename('fullpath'));
repoRoot = fileparts(fileparts(fileparts(here)));
testCase.TestData.here = here;
testCase.TestData.repoRoot = repoRoot;
testCase.TestData.modelXml = fullfile(repoRoot, 'models', 'packaged', 'myoHand', 'model', 'model.xml');
testCase.TestData.binDir = fullfile(repoRoot, 'build', 'windows-prebuilt-release-msvc', 'bin');
testCase.TestData.workerExe = fullfile(testCase.TestData.binDir, 'biomech_matlab_worker.exe');
addpath(here);
end

function [handle, caps, state, testCase] = openWorker(testCase, modelXml, workerExe)
%OPENWORKER Load a model and return an auto-destroyed handle plus caps/state.
assert(isfile(modelXml), 'test_biomech_control_plane:model', 'Missing packaged myoHand model.');
assert(isfile(workerExe), 'test_biomech_control_plane:worker', 'Missing biomech_matlab_worker.exe.');
% Keep the worker's runtime DLLs reachable for the load.
binDir = fileparts(workerExe);
previousPath = getenv('PATH');
setenv('PATH', [binDir pathsep previousPath]);
testCase.addTeardown(@() setenv('PATH', previousPath));
handle = biomech_mex('load', modelXml, false, workerExe);
testCase.addTeardown(@() biomech_mex('destroy', handle));
caps = biomech_mex('capabilities', handle);
state = biomech_mex('state', handle);
end

% ---------------------------------------------------------------------------
% Existing control-plane coverage (capabilities, gravity, inverse/force, pose,
% CMC timestamps, malformed-fit rejection, orderly teardown).
% ---------------------------------------------------------------------------
function testControlPlane(testCase)
d = testCase.TestData;
[handle, caps, ~] = openWorker(testCase, d.modelXml, d.workerExe);
manifest = jsondecode(biomech_mex('manifest', handle));
assert(caps.nq == manifest.counts.nq && caps.nv == manifest.counts.nv && caps.nu == manifest.counts.nu, ...
    'test_biomech_control_plane:capabilities', 'Worker dimensions do not match its manifest.');

% The handle-less 'abi' op advertises the worker's built-in ABI so MexSession
% can negotiate a real minor before the first load. It must agree with the
% per-handle capabilities and expose the wrapper's expected major (0).
abi = biomech_mex('abi', d.workerExe);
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

% ---------------------------------------------------------------------------
% Positive kinematic-fit regression: identity fit to the model's own site pose.
% ---------------------------------------------------------------------------
function testPositiveSiteFitRegression(testCase)
d = testCase.TestData;
[handle, caps, state] = openWorker(testCase, d.modelXml, d.workerExe);
testCase.assumeTrue(logical(caps.kinematic_fit), 'Worker does not advertise kinematic_fit.');

point = state.site_pose(1:3, 1)';
captureNs = int64(1234567);
obs = struct('space', 'world_3d', 'capture_time_ns', captureNs, ...
    'target_type', 0, 'target_id', 0, 'point', point, 'confidence', 1.0);
fit = biomech_mex('fit_observations', handle, obs);
diag = fit.diagnostics;

% qpos dimensions match the model.
assert(numel(fit.qpos) == caps.nq, 'test_biomech_control_plane:fitDim', ...
    'Fit qpos length %d does not match nq=%d.', numel(fit.qpos), caps.nq);
% Every observation matched, none rejected, and the solve converged.
assert(diag.matched_count == 1 && diag.rejected_count == 0, ...
    'test_biomech_control_plane:fitMatched', 'Identity fit must match its single observation.');
assert(diag.observation_count == 1, 'test_biomech_control_plane:fitObsCount', ...
    'Fit observation_count must equal the batch size.');
assert(logical(diag.converged), 'test_biomech_control_plane:fitConverged', ...
    'Identity fit must converge.');
% The target IS the current pose, so the residual starts near zero and stays
% there. Bound both, and require the fit not to worsen the residual.
assert(diag.residual_rms_before < 1e-3 && diag.residual_rms_after < 1e-3, ...
    'test_biomech_control_plane:fitResidual', ...
    'Identity-fit residuals must be near zero (before=%.3e after=%.3e).', ...
    diag.residual_rms_before, diag.residual_rms_after);
assert(diag.residual_rms_after <= diag.residual_rms_before + 1e-9, ...
    'test_biomech_control_plane:fitResidualWorse', 'Fit must not worsen the residual.');
% Timestamps preserved; model generation is a positive integer.
assert(diag.capture_time_ns == double(captureNs), ...
    'test_biomech_control_plane:fitCaptureTs', 'Fit did not echo the capture timestamp.');
assert(diag.model_generation >= 1, 'test_biomech_control_plane:fitModelGen', ...
    'Fit model_generation must be a positive integer.');

% Fits are candidate-only: the live simulation state must be unchanged.
stateAfter = biomech_mex('state', handle);
assert(isequal(state.qpos, stateAfter.qpos), ...
    'test_biomech_control_plane:fitLiveState', 'Kinematic fit must not mutate live qpos.');

fprintf('Positive SITE fit: matched=%d rejected=%d converged=%d before=%.3e after=%.3e gen=%d.\n', ...
    diag.matched_count, diag.rejected_count, diag.converged, ...
    diag.residual_rms_before, diag.residual_rms_after, diag.model_generation);
end

% ---------------------------------------------------------------------------
% Multi-point SITE and BODY identity batches.
% ---------------------------------------------------------------------------
function testMultiPointSiteAndBodyBatches(testCase)
d = testCase.TestData;
[handle, caps, state] = openWorker(testCase, d.modelXml, d.workerExe);
testCase.assumeTrue(logical(caps.kinematic_fit), 'Worker does not advertise kinematic_fit.');

% SITE batch: the first three site world positions.
siteIds = [0 1 2];
sitePoints = zeros(numel(siteIds), 3);
for k = 1:numel(siteIds)
    sitePoints(k, :) = state.site_pose(1:3, siteIds(k) + 1)';
end
siteObs = struct('space', 'world_3d', 'capture_time_ns', int64(2000), ...
    'target_type', zeros(numel(siteIds), 1), 'target_id', siteIds(:), ...
    'point', sitePoints, 'confidence', ones(numel(siteIds), 1));
siteFit = biomech_mex('fit_observations', handle, siteObs);
assert(siteFit.diagnostics.matched_count == numel(siteIds) && ...
    siteFit.diagnostics.rejected_count == 0 && ...
    siteFit.diagnostics.observation_count == numel(siteIds), ...
    'test_biomech_control_plane:siteBatch', 'Multi-point SITE batch did not match all observations.');
assert(numel(siteFit.qpos) == caps.nq, 'test_biomech_control_plane:siteBatchDim', ...
    'SITE batch qpos length must equal nq.');

% BODY batch: the first and sixth body world positions.
bodyIds = [0 5];
bodyPoints = [state.body_pose(1:3, 1)'; state.body_pose(1:3, 6)'];
bodyObs = struct('space', 'world_3d', 'capture_time_ns', int64(3000), ...
    'target_type', ones(numel(bodyIds), 1), 'target_id', bodyIds(:), ...
    'point', bodyPoints, 'confidence', ones(numel(bodyIds), 1));
bodyFit = biomech_mex('fit_observations', handle, bodyObs);
assert(bodyFit.diagnostics.matched_count == numel(bodyIds) && ...
    bodyFit.diagnostics.rejected_count == 0 && ...
    bodyFit.diagnostics.observation_count == numel(bodyIds), ...
    'test_biomech_control_plane:bodyBatch', 'Multi-point BODY batch did not match all observations.');

% Live state stays untouched across both candidate-only fits.
stateAfter = biomech_mex('state', handle);
assert(isequal(state.qpos, stateAfter.qpos), ...
    'test_biomech_control_plane:batchLiveState', 'Batch fits must not mutate live qpos.');
end

% ---------------------------------------------------------------------------
% Invalid target ids/types, image-without-camera, and low-confidence rejection.
% ---------------------------------------------------------------------------
function testInvalidFitInputs(testCase)
d = testCase.TestData;
[handle, caps, state] = openWorker(testCase, d.modelXml, d.workerExe);
testCase.assumeTrue(logical(caps.kinematic_fit), 'Worker does not advertise kinematic_fit.');

% Out-of-range site target id is rejected by the native fitter.
outOfRange = struct('space', 'world_3d', 'capture_time_ns', int64(4000), ...
    'target_type', 0, 'target_id', caps.nsite + 1000, 'point', [0 0 0], 'confidence', 1);
verifyWorkerRejects(testCase, handle, outOfRange, 'out-of-range target id');

% Invalid target_type (neither SITE=0 nor BODY=1) is rejected.
badType = struct('space', 'world_3d', 'capture_time_ns', int64(5000), ...
    'target_type', 2, 'target_id', 0, 'point', [0 0 0], 'confidence', 1);
verifyWorkerRejects(testCase, handle, badType, 'invalid target type');

% image_2d without camera metadata is rejected.
imageNoCamera = struct('space', 'image_2d', 'capture_time_ns', int64(6000), ...
    'target_type', 0, 'target_id', 0, 'point', [100 100 0], 'confidence', 1);
verifyWorkerRejects(testCase, handle, imageNoCamera, 'image_2d without camera');

% A non-positive confidence point is COUNTED as rejected but still solves the
% remaining matched observation.
mixed = struct('space', 'world_3d', 'capture_time_ns', int64(7000), ...
    'target_type', [0; 0], 'target_id', [0; 1], ...
    'point', [state.site_pose(1:3, 1)'; state.site_pose(1:3, 2)'], 'confidence', [1; 0]);
mixedFit = biomech_mex('fit_observations', handle, mixed);
assert(mixedFit.diagnostics.observation_count == 2 && ...
    mixedFit.diagnostics.matched_count == 1 && ...
    mixedFit.diagnostics.rejected_count == 1, ...
    'test_biomech_control_plane:lowConfidence', ...
    'A zero-confidence observation must be counted as rejected while the batch still solves.');
end

function verifyWorkerRejects(testCase, handle, observation, label)
%VERIFYWORKERREJECTS Assert a fit request is rejected with worker_status.
failed = false;
try
    biomech_mex('fit_observations', handle, observation);
catch err
    failed = strcmp(err.identifier, 'biomech_mex:worker_status');
end
assert(failed, 'test_biomech_control_plane:invalidFit', ...
    'The worker must reject %s.', label);
testCase.verifyTrue(failed);
end

% ---------------------------------------------------------------------------
% Image-camera metadata: a pinhole projection of the true site must match.
% ---------------------------------------------------------------------------
function testImageCameraFit(testCase)
d = testCase.TestData;
[handle, caps, state] = openWorker(testCase, d.modelXml, d.workerExe);
testCase.assumeTrue(logical(caps.kinematic_fit), 'Worker does not advertise kinematic_fit.');

% Camera at the world origin with identity orientation looks down +Z. Project
% the true site-0 position to a pixel so the fit residual is essentially zero.
sitePos = state.site_pose(1:3, 1);
testCase.assumeTrue(sitePos(3) > 0, 'Site-0 must be in front of the identity camera for this test.');
fx = 600; fy = 600; cx = 320; cy = 240;
u = fx * sitePos(1) / sitePos(3) + cx;
v = fy * sitePos(2) / sitePos(3) + cy;
camera = struct('image_width', 640, 'image_height', 480, ...
    'fx', fx, 'fy', fy, 'cx', cx, 'cy', cy, ...
    'cam_from_world_quat', [1 0 0 0], 'cam_from_world_pos', [0 0 0]);
obs = struct('space', 'image_2d', 'capture_time_ns', int64(8000), ...
    'target_type', 0, 'target_id', 0, 'point', [u v 0], 'confidence', 1, 'camera', camera);
fit = biomech_mex('fit_observations', handle, obs);
assert(fit.diagnostics.matched_count == 1 && fit.diagnostics.rejected_count == 0, ...
    'test_biomech_control_plane:imageCamera', 'Projected image-space site must match.');
assert(fit.diagnostics.residual_rms_after < 1e-2, ...
    'test_biomech_control_plane:imageCameraResidual', ...
    'Projected image-space fit residual must be small (after=%.3e).', ...
    fit.diagnostics.residual_rms_after);
end

% ---------------------------------------------------------------------------
% Staged/checked-in lockstep bundle: matched artifact hashes + a live fit.
% ---------------------------------------------------------------------------
function testStagedBundleProvenance(testCase)
d = testCase.TestData;
bundleDir = resolveBundleDir(d.repoRoot);
testCase.assumeNotEmpty(bundleDir, ...
    'No staged/checked-in bundle directory with a provenance manifest was found.');
provenancePath = fullfile(bundleDir, 'biomech_bundle_provenance.json');
provenance = jsondecode(fileread(provenancePath));

% Provenance carries the required fields.
assert(isfield(provenance, 'protocol_version') && isfield(provenance, 'native_abi') && ...
    isfield(provenance, 'capabilities') && isfield(provenance, 'source_revision') && ...
    isfield(provenance, 'artifacts'), ...
    'test_biomech_control_plane:provenanceFields', ...
    'Bundle provenance is missing required fields.');
caps = provenance.capabilities;
assert(caps.nq >= 1 && caps.nv >= 1 && caps.nu >= 1, ...
    'test_biomech_control_plane:provenanceDims', 'Provenance capability dimensions are invalid.');

% Every recorded artifact is present in the bundle with a matching SHA-256.
artifacts = provenance.artifacts;
for i = 1:numel(artifacts)
    entry = artifacts(i);
    artifactPath = fullfile(bundleDir, entry.name);
    assert(isfile(artifactPath), 'test_biomech_control_plane:bundleArtifact', ...
        'Bundle is missing artifact %s.', entry.name);
    actual = sha256File(artifactPath);
    assert(strcmpi(actual, entry.sha256), 'test_biomech_control_plane:bundleHash', ...
        'Bundle artifact %s hash %s does not match recorded %s.', entry.name, actual, entry.sha256);
end

% The checked-in bundle must be loadable and produce a valid identity fit.
workerExe = fullfile(bundleDir, 'biomech_matlab_worker.exe');
previousPath = getenv('PATH');
setenv('PATH', [bundleDir pathsep previousPath]);
testCase.addTeardown(@() setenv('PATH', previousPath));
% Prefer the bundled MEX on the path so the checked-in pair is what runs.
addpath(bundleDir);
testCase.addTeardown(@() rmpath(bundleDir));

handle = biomech_mex('load', d.modelXml, false, workerExe);
testCase.addTeardown(@() biomech_mex('destroy', handle));
liveCaps = biomech_mex('capabilities', handle);
assert(liveCaps.nq == caps.nq && liveCaps.nu == caps.nu && liveCaps.nv == caps.nv, ...
    'test_biomech_control_plane:bundleCaps', ...
    'Checked-in bundle dimensions disagree with its provenance.');
state = biomech_mex('state', handle);
if liveCaps.kinematic_fit
    obs = struct('space', 'world_3d', 'capture_time_ns', int64(1000), ...
        'target_type', 0, 'target_id', 0, 'point', state.site_pose(1:3, 1)', 'confidence', 1);
    fit = biomech_mex('fit_observations', handle, obs);
    assert(fit.diagnostics.matched_count == 1 && fit.diagnostics.rejected_count == 0, ...
        'test_biomech_control_plane:bundleFit', 'Checked-in bundle failed the identity fit.');
    stateAfter = biomech_mex('state', handle);
    assert(isequal(state.qpos, stateAfter.qpos), ...
        'test_biomech_control_plane:bundleLiveState', 'Bundle fit must not mutate live qpos.');
end
fprintf('Checked-in bundle validated: %d artifacts, protocol %d, ABI %d.%d.\n', ...
    numel(artifacts), provenance.protocol_version, ...
    provenance.native_abi.major, provenance.native_abi.minor);
end

function bundleDir = resolveBundleDir(repoRoot)
%RESOLVEBUNDLEDIR Locate the checked-in/staged bundle directory.
%   Honors BIOMECH_MATLAB_BUNDLE_DIR, then falls back to the Mudra matlab
%   directory two levels above the runtime submodule root. Returns '' when no
%   provenance manifest is found.
bundleDir = '';
candidates = {};
env = getenv('BIOMECH_MATLAB_BUNDLE_DIR');
if ~isempty(env)
    candidates{end + 1} = env;
end
candidates{end + 1} = char(fullfile(repoRoot, '..', '..', 'matlab'));
for i = 1:numel(candidates)
    if isfile(fullfile(candidates{i}, 'biomech_bundle_provenance.json'))
        bundleDir = candidates{i};
        return;
    end
end
end

function hash = sha256File(path)
%SHA256FILE Lowercase hex SHA-256 of a file via the Java security provider.
digest = java.security.MessageDigest.getInstance('SHA-256');
stream = java.io.FileInputStream(path);
cleanup = onCleanup(@() stream.close());
buffer = java.lang.reflect.Array.newInstance(java.lang.Byte.TYPE, 65536);
read = stream.read(buffer);
while read > 0
    digest.update(buffer, 0, read);
    read = stream.read(buffer);
end
raw = typecast(digest.digest(), 'uint8');
hash = lower(reshape(dec2hex(raw, 2)', 1, []));
end
