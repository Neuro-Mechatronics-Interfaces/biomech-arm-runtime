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

there = fullfile(here, "..", "..", "..", "..", "..", "matlab"); 
if isfolder(there)
    copyfile(fullfile(here,  ['biomech_mex.' mexext]), fullfile(there, ['biomech_mex.' mexext]));
    fprintf('\t->\t (and copied it to %s)\n', fullfile(there, ['biomech_mex.' mexext]));
end

end
