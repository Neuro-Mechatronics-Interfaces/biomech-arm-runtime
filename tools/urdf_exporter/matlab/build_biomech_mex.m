function build_biomech_mex(repoRoot, buildDir)
%BUILD_BIOMECH_MEX Build the MATLAB gateway for the host-native worker.
%
%   build_biomech_mex()
%   build_biomech_mex(repoRoot, buildDir)
%
% The desktop runtime, MuJoCo DLL, and biomech_matlab_worker executable must
% already be built. The MEX itself does not link either native runtime.

here = fileparts(mfilename('fullpath'));
if ~ispc
    error('biomech_mex:platform', 'The initial worker gateway supports Windows MATLAB only.');
end
if nargin < 1 || isempty(repoRoot)
    repoRoot = fileparts(fileparts(fileparts(here)));
end
if nargin < 2 || isempty(buildDir)
    buildDir = fullfile(repoRoot, 'build', 'windows-prebuilt-release-msvc', 'bin');
end

sourceFile = fullfile(here, 'biomech_mex.cpp');
if ~isfile(sourceFile)
    error('biomech_mex:source', 'Missing source file: %s', sourceFile);
end
if ~isfolder(buildDir)
    error('biomech_mex:path', 'Expected include/build directory does not exist.');
end
worker = fullfile(buildDir, 'biomech_matlab_worker.exe');
if ispc && ~isfile(worker)
    error('biomech_mex:worker', 'Missing worker executable: %s', worker);
end
% The gateway only depends on MATLAB's MEX API and Windows named pipes.
mex('-R2018a', ['-I' here], sourceFile, '-output', fullfile(here, 'biomech_mex'));
fprintf('Built %s\n', fullfile(here, ['biomech_mex.' mexext]));

% Stage the whole gateway bundle in lockstep. The MEX, the host-native worker,
% and the two runtime DLLs (biomech.dll, mujoco.dll) must never drift apart, so
% they are copied together with a provenance manifest and only after every input
% is present. Staging aborts (before touching the checked-in matlab directory) if
% any native artifact is missing.
there = char(fullfile(here, "..", "..", "..", "..", "..", "matlab"));
if isfolder(there)
    stage_biomech_bundle(repoRoot, buildDir, there, fullfile(here, ['biomech_mex.' mexext]));
else
    fprintf('Skipping bundle staging: destination directory not found (%s)\n', there);
end

end
