function varargout = launchFSAESimulationApp()
%LAUNCHFSAESIMULATIONAPP 启动 FSAE 整车仿真图形界面。

if nargout > 1
    error("FSAE:App:TooManyOutputs");
end

projectRoot = string(fileparts(fileparts(mfilename("fullpath"))));
addpath(fullfile(projectRoot, "apps"), "-begin");
visible = "on";
if strcmp(getenv("FSAE_SIMULATION_APP_VISIBLE"), "off")
    visible = "off";
end
app = FSAESimulationApp(ProjectRoot = projectRoot, Visible = visible);
setappdata(app.UIFigure, "FSAESimulationApp", app);
if nargout == 1
    varargout{1} = app;
end
end
