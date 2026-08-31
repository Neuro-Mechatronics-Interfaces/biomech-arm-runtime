function provenance = stage_biomech_bundle(repoRoot, buildDir, destDir, mexFile)
%STAGE_BIOMECH_BUNDLE Stage the matched MATLAB gateway bundle in lockstep.
%
%   provenance = stage_biomech_bundle(repoRoot, buildDir, destDir, mexFile)
%
% Copies the four native artifacts that must never drift apart -- the MEX
% gateway (biomech_mex.<mexext>), the host-native worker
% (biomech_matlab_worker.exe), and the two runtime DLLs (biomech.dll,
% mujoco.dll) -- into destDir as one verified unit, together with a provenance
% manifest (biomech_bundle_provenance.json) recording the protocol version,
% negotiated native ABI, model capability dimensions, source revision, and a
% SHA-256 hash of every artifact.
%
% All inputs are validated before anything is copied: a missing input aborts
% with no partial replacement. The bundle is assembled in a temporary staging
% directory and only swapped into destDir after every artifact and the
% provenance file are present, so a checked-in bundle is never left half
% updated. The worker is spawned once through the freshly built MEX to read the
% ABI and capability dimensions the shipped worker actually reports.
%
% Arguments (all optional; sensible defaults are derived from this file):
%   repoRoot  runtime repository root (default: four levels above this file).
%   buildDir  directory holding the native worker + DLLs
%             (default: build/windows-prebuilt-release-msvc/bin under repoRoot).
%   destDir   bundle destination (default: <repoRoot>/../../matlab, the
%             checked-in Mudra matlab directory next to biomech_live_demo.m).
%   mexFile   freshly built MEX to stage (default: biomech_mex.<mexext> beside
%             this file).

here = fileparts(mfilename('fullpath'));
if nargin < 1 || isempty(repoRoot)
    repoRoot = fileparts(fileparts(fileparts(here)));
end
if nargin < 2 || isempty(buildDir)
    buildDir = fullfile(repoRoot, 'build', 'windows-prebuilt-release-msvc', 'bin');
end
if nargin < 3 || isempty(destDir)
    % The Mudra matlab directory lives two levels above the runtime submodule
    % root (<repo>/third_party/biomech-arm-runtime -> <repo>/matlab).
    destDir = fullfile(repoRoot, '..', '..', 'matlab');
end
if nargin < 4 || isempty(mexFile)
    mexFile = fullfile(here, ['biomech_mex.' mexext]);
end

if ~ispc
    error('biomech_bundle:platform', 'The MATLAB gateway bundle is Windows-only.');
end
if ~isfolder(buildDir)
    error('biomech_bundle:build', 'Missing native build directory: %s', buildDir);
end
if ~isfolder(destDir)
    error('biomech_bundle:dest', 'Missing bundle destination directory: %s', destDir);
end

% -- 1. Resolve and validate every input up front (no partial copy on failure).
workerExe = fullfile(buildDir, 'biomech_matlab_worker.exe');
biomechDll = fullfile(buildDir, 'biomech.dll');
mujocoDll = fullfile(buildDir, 'mujoco.dll');
inputs = struct( ...
    'name', {['biomech_mex.' mexext], 'biomech_matlab_worker.exe', 'biomech.dll', 'mujoco.dll'}, ...
    'path', {mexFile, workerExe, biomechDll, mujocoDll});
for i = 1:numel(inputs)
    if ~isfile(inputs(i).path)
        error('biomech_bundle:input', 'Missing bundle input %s: %s', inputs(i).name, inputs(i).path);
    end
end

% -- 2. Probe the shipped worker for the ABI + capability dimensions. Use the
% freshly built MEX and the resolved worker so the recorded dimensions describe
% exactly the pair being staged. The worker must be reachable through PATH for
% its runtime DLLs, so prepend the build directory for the probe.
addpath(here);
previousPath = getenv('PATH');
cleanupPath = onCleanup(@() setenv('PATH', previousPath));
setenv('PATH', [buildDir pathsep previousPath]);

modelXml = fullfile(repoRoot, 'models', 'packaged', 'myoHand', 'model', 'model.xml');
if ~isfile(modelXml)
    error('biomech_bundle:model', 'Missing packaged myoHand model for the capability probe: %s', modelXml);
end
abi = biomech_mex('abi', workerExe);
handle = biomech_mex('load', modelXml, false, workerExe);
handleCleanup = onCleanup(@() biomech_mex('destroy', handle));
caps = biomech_mex('capabilities', handle);
if abi.major ~= 0 || abi.minor ~= caps.abi_minor
    error('biomech_bundle:abi', ...
        'Worker ABI (%d.%d) disagrees with loaded capabilities minor (%d).', ...
        abi.major, abi.minor, caps.abi_minor);
end

% -- 3. Compute artifact hashes and gather provenance.
provenance = struct();
provenance.schema = 'biomech-matlab-bundle/1';
provenance.generated_at_utc = char(datetime('now', 'TimeZone', 'UTC', 'Format', 'yyyy-MM-dd''T''HH:mm:ss''Z'''));
provenance.protocol_version = read_protocol_version(here);
provenance.native_abi = struct('major', abi.major, 'minor', abi.minor, 'packed', caps.abi_version);
provenance.capabilities = struct( ...
    'nq', caps.nq, 'nv', caps.nv, 'nu', caps.nu, 'nsite', caps.nsite, 'nbody', caps.nbody, ...
    'set_gravity', logical(caps.set_gravity), 'inverse_activation', logical(caps.inverse_activation), ...
    'generalized_force', logical(caps.generalized_force), 'kinematic_fit', logical(caps.kinematic_fit), ...
    'evaluate_pose', logical(caps.evaluate_pose), 'cmc_trajectory', logical(caps.cmc_trajectory));
provenance.source_revision = read_source_revision(repoRoot);
provenance.mexext = mexext;

artifacts = repmat(struct('name', '', 'sha256', '', 'bytes', uint64(0)), 1, numel(inputs));
for i = 1:numel(inputs)
    info = dir(inputs(i).path);
    artifacts(i) = struct('name', inputs(i).name, ...
        'sha256', sha256_of_file(inputs(i).path), 'bytes', uint64(info.bytes));
end
provenance.artifacts = artifacts;

% -- 4. Assemble the bundle in a temporary staging directory. Nothing under
% destDir is touched until every file is staged and the provenance is written.
staging = tempname;
mkdir(staging);
stagingCleanup = onCleanup(@() safe_rmdir(staging));
for i = 1:numel(inputs)
    stagedPath = fullfile(staging, inputs(i).name);
    copyfile(inputs(i).path, stagedPath);
    if ~isfile(stagedPath)
        error('biomech_bundle:stage', 'Failed to stage %s.', inputs(i).name);
    end
end
provenanceName = 'biomech_bundle_provenance.json';
provenanceStaged = fullfile(staging, provenanceName);
write_json(provenanceStaged, provenance);

% Verify the staged copies reproduce the recorded hashes before replacement.
for i = 1:numel(artifacts)
    stagedHash = sha256_of_file(fullfile(staging, artifacts(i).name));
    if ~strcmp(stagedHash, artifacts(i).sha256)
        error('biomech_bundle:verify', 'Staged %s hash mismatch.', artifacts(i).name);
    end
end

% -- 5. Swap the verified staging set into the destination.
for i = 1:numel(inputs)
    copyfile(fullfile(staging, inputs(i).name), fullfile(destDir, inputs(i).name));
end
copyfile(provenanceStaged, fullfile(destDir, provenanceName));

fprintf('Staged biomech MATLAB bundle into %s\n', destDir);
fprintf('  protocol %d, ABI %d.%d, nq=%d nv=%d nu=%d nsite=%d nbody=%d, source %s\n', ...
    provenance.protocol_version, abi.major, abi.minor, caps.nq, caps.nv, caps.nu, ...
    caps.nsite, caps.nbody, provenance.source_revision);
for i = 1:numel(artifacts)
    fprintf('  %-28s %s\n', artifacts(i).name, artifacts(i).sha256);
end
end

function version = read_protocol_version(here)
%READ_PROTOCOL_VERSION Parse kProtocolVersion from worker_protocol.hpp.
version = NaN;
header = fullfile(here, 'worker_protocol.hpp');
if ~isfile(header), return; end
text = fileread(header);
token = regexp(text, 'kProtocolVersion\s*=\s*(\d+)', 'tokens', 'once');
if ~isempty(token)
    version = str2double(token{1});
end
end

function rev = read_source_revision(repoRoot)
%READ_SOURCE_REVISION Best-effort git revision of the runtime submodule.
rev = 'unknown';
try
    [status, out] = system(sprintf('git -C "%s" rev-parse HEAD', repoRoot));
    if status == 0
        rev = strtrim(out);
        [dirtyStatus, dirtyOut] = system(sprintf('git -C "%s" status --porcelain', repoRoot));
        if dirtyStatus == 0 && ~isempty(strtrim(dirtyOut))
            rev = [rev '-dirty'];
        end
    end
catch
    rev = 'unknown';
end
end

function hash = sha256_of_file(path)
%SHA256_OF_FILE Lowercase hex SHA-256 of a file via the Java security provider.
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

function write_json(path, value)
%WRITE_JSON Write a struct to a UTF-8 JSON file (pretty-printed when available).
try
    text = jsonencode(value, 'PrettyPrint', true);
catch
    text = jsonencode(value);
end
fid = fopen(path, 'w', 'n', 'UTF-8');
if fid < 0
    error('biomech_bundle:json', 'Cannot write provenance file: %s', path);
end
closeFid = onCleanup(@() fclose(fid));
fwrite(fid, text, 'char');
end

function safe_rmdir(path)
if isfolder(path)
    try
        rmdir(path, 's');
    catch
        % Best-effort cleanup of the temporary staging directory.
    end
end
end
