function startSATKSession()
%STARTSATKSESSION Start a persistent MATLAB session for agent model tools.

projectRoot = fileparts(fileparts(mfilename("fullpath")));
toolkitRoot = string(getenv("SATK_ROOT"));
if strlength(toolkitRoot) == 0
    homeDir = string(getenv("USERPROFILE"));
    if strlength(homeDir) == 0
        homeDir = string(getenv("HOME"));
    end
    toolkitRoot = fullfile(homeDir, ".matlab", ...
        "agentic-toolkits", "simulink");
end
assert(isfolder(toolkitRoot), "FSAE:SATK:ToolkitNotFound", ...
    "Simulink Agentic Toolkit was not found at '%s'. Set SATK_ROOT or install the toolkit before calling startSATKSession.", ...
    toolkitRoot);

addpath(char(toolkitRoot));
satk_initialize;
cd(projectRoot);
fprintf("SATK session ready for project: %s\n", projectRoot);
end
