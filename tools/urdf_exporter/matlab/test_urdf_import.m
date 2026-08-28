function robot = test_urdf_import(urdfPath)
%TEST_URDF_IMPORT Smoke-test a generated URDF with Robotics System Toolbox.

if nargin < 1 || isempty(urdfPath)
    error('test_urdf_import:argument', 'Pass the path to <export>/<model>.urdf.');
end
if ~isfile(urdfPath)
    error('test_urdf_import:file', 'URDF does not exist: %s', urdfPath);
end

robot = importrobot(urdfPath, 'MeshPath', fileparts(urdfPath));
robot.DataFormat = 'row';
if isempty(robot.Bodies)
    error('test_urdf_import:empty', 'Imported URDF contains no bodies.');
end
fprintf('Imported %s: %d bodies, %d non-fixed joints.\n', urdfPath, ...
    numel(robot.Bodies), numel(homeConfiguration(robot)));
end
