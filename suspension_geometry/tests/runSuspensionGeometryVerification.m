function results = runSuspensionGeometryVerification()
%RUNSUSPENSIONGEOMETRYVERIFICATION Run isolated geometry/GUI verification.
folder = fileparts(fileparts(mfilename('fullpath')));
addpath(folder);
results = runtests(fullfile(folder,'tests','TestSuspensionGeometry.m'));
assertSuccess(results);
output = fullfile(folder,'results');
if ~isfolder(output), mkdir(output); end
app = suspensionGeometryGUI();
cleanup = onCleanup(@()delete(app.Figure));
assert(~app.Figure.UserData.Dirty,'Default GUI failed to solve.');
drawnow; pause(1);
app.ExportTo(output);
drawnow; pause(1);
exportapp(app.Figure,fullfile(output,'gui_preview.png'));
save(fullfile(output,'verification.mat'),'results');
end
