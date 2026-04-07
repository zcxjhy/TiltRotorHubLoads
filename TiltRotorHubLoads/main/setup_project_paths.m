function projectRoot = setup_project_paths()
%SETUP_PROJECT_PATHS Add project subfolders to the MATLAB search path.
% Inputs:
%   None.
% Outputs:
%   projectRoot [char] Absolute path to the project root directory. Units: not applicable.

mainDir = fileparts(mfilename("fullpath"));
projectRoot = fileparts(mainDir);

projectFolders = {
    "config"
    "model"
    "kinematics"
    "aero"
    "structures"
    "trim"
    "solver"
    "loads"
    "post"
    "tests"
    "docs"
    "data"
    };

for folderIndex = 1:numel(projectFolders)
    folderPath = fullfile(projectRoot, projectFolders{folderIndex});
    if exist(folderPath, "dir") ~= 0
        addpath(folderPath);
    end
end
end
