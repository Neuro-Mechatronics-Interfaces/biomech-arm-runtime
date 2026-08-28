function state = test_biomech_mex(modelXml, workerExe)
%TEST_BIOMECH_MEX Exercise the host-native MATLAB C-ABI gateway in lockstep.

if nargin < 1 || isempty(modelXml)
    error('test_biomech_mex:argument', 'Pass a packaged model/model.xml path.');
end
if nargin < 2 || isempty(workerExe)
    workerExe = getenv('BIOMECH_MATLAB_WORKER');
end
if isempty(workerExe)
    error('test_biomech_mex:worker', 'Pass biomech_matlab_worker.exe or set BIOMECH_MATLAB_WORKER.');
end
setenv('BIOMECH_MATLAB_WORKER', workerExe);
handle = biomech_mex('load', modelXml, false, workerExe);
cleanup = onCleanup(@() biomech_mex('destroy', handle));
manifest = jsondecode(biomech_mex('manifest', handle));
channelCount = numel(manifest.activation_channels);
excitation = zeros(1, channelCount, 'single');
biomech_mex('submit', handle, uint64(1), int64(1), excitation);
status = biomech_mex('step', handle, uint64(1));
if status ~= 0 && status ~= -9
    error('test_biomech_mex:step', 'bio_step_frame returned %d.', status);
end
state = biomech_mex('state', handle);
if isempty(state) || numel(state.qpos) ~= manifest.counts.nq
    error('test_biomech_mex:state', 'State qpos dimensions do not match manifest.');
end
fprintf('MEX smoke test passed: nq=%d, nu=%d, sim_time=%.6g s.\n', ...
    numel(state.qpos), channelCount, state.sim_time_s);
end
