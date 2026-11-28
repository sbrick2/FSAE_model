% 运行此脚本即可打开独立悬架硬点 GUI，不需要初始化整车项目。
suspensionGeometryFolder = fileparts(mfilename('fullpath'));
addpath(suspensionGeometryFolder);
suspensionApp = suspensionGeometryGUI();
