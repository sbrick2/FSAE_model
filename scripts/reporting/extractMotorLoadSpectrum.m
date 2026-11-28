function spectrum = extractMotorLoadSpectrum(sourceFile, options)
%EXTRACTMOTORLOADSPECTRUM Extract signed motor-shaft duty from a saved lap.
%   S = EXTRACTMOTORLOADSPECTRUM(FILE) exports the original torque, speed and
%   mechanical-power histories, time-weighted torque/RPM distributions,
%   per-motor statistics, MAT data and PNG charts beside the saved result.
%   Motor order is [FL FR RL RR]. No smoothing or resampling is applied.
%   Dwell weights are trapezoidal nodal weights for the actual timestamps;
%   their sum equals the recorded duration, including irregular solver steps.
%
%   Options: OutputFolder (default: <source folder>/motor_load_spectrum),
%   RPMBinWidth (default: 500 rpm), TorqueBinWidth (default: 5 N*m),
%   SavePlots (default: true). Bins retain signed speed and torque.
%   Positive/negative mechanical power defines motoring/generating time.
%   This is an operating-duty spectrum, not a fatigue rainflow count.

arguments
    sourceFile (1, 1) string
    options.OutputFolder (1, 1) string = ""
    options.RPMBinWidth (1, 1) double {mustBeFinite, mustBePositive} = 500
    options.TorqueBinWidth (1, 1) double {mustBeFinite, mustBePositive} = 5
    options.SavePlots (1, 1) logical = true
end

[result, sourceFile] = loadLapSimulationResult(sourceFile);
time = double(result.Time(:));
assert(numel(time) >= 2, "FSAE:MotorSpectrum:TooShort", ...
    "At least two timestamps are required.");
torque = requireMotorData(result.Powertrain, "MotorTorqueActual", numel(time));
speed = requireMotorData(result.Powertrain, "MotorSpeed", numel(time));
rpm = speed * 60 / (2*pi);
power = torque .* speed;
step = diff(time);
weights = [step(1)/2; (step(1:end-1)+step(2:end))/2; step(end)/2];
duration = time(end)-time(1);
assert(abs(sum(weights)-duration) < 1e-10*max(1,duration), ...
    "FSAE:MotorSpectrum:Duration", "Dwell weights do not conserve duration.");
motors = ["FL" "FR" "RL" "RR"];
rpmEdges = makeEdges(rpm, options.RPMBinWidth);
torqueEdges = makeEdges(torque, options.TorqueBinWidth);

history = table(time, weights, 'VariableNames', {'Time_s','DwellWeight_s'});
history.Properties.VariableUnits = {'s','s'};
for k = 1:4
    names = motors(k) + ["_Torque_Nm","_Speed_rad_s","_Speed_rpm", ...
        "_MechanicalPower_W"];
    history = [history, array2table([torque(:,k),speed(:,k),rpm(:,k),power(:,k)], ...
        'VariableNames', names)]; %#ok<AGROW>
    history.Properties.VariableUnits(end-3:end) = {'N*m','rad/s','rpm','W'};
end
motorDuty = array2timetable(table2array(history(:,3:end)), ...
    'RowTimes', seconds(time), 'VariableNames', history.Properties.VariableNames(3:end));
motorDuty.Properties.DimensionNames{1} = 'Time';
motorDuty.Properties.VariableUnits = history.Properties.VariableUnits(3:end);

% Keep each motor separate: total fleet dwell is four times run duration.
dwell = zeros(numel(rpmEdges)-1, numel(torqueEdges)-1, 4);
jointTables = cell(4,1);
torqueTables = cell(4,1);
[rpmBin, torqueBin] = ndgrid(1:size(dwell,1), 1:size(dwell,2));
for k = 1:4
    samples = table(discretize(rpm(:,k),rpmEdges), ...
        discretize(torque(:,k),torqueEdges), weights, ...
        'VariableNames', {'RPMBin','TorqueBin','Dwell_s'});
    assert(~anymissing(samples), "FSAE:MotorSpectrum:BinCoverage", ...
        "Spectrum bins must include all samples.");
    grouped = groupsummary(samples, ["RPMBin","TorqueBin"], "sum", "Dwell_s");
    matrix = zeros(size(dwell,1),size(dwell,2));
    matrix(sub2ind(size(matrix),grouped.RPMBin,grouped.TorqueBin)) = grouped.sum_Dwell_s;
    dwell(:,:,k) = matrix;
    jointTables{k} = table(repmat(motors(k),numel(matrix),1), ...
        reshape(rpmEdges(rpmBin(:)),[],1), reshape(rpmEdges(rpmBin(:)+1),[],1), ...
        reshape(torqueEdges(torqueBin(:)),[],1), reshape(torqueEdges(torqueBin(:)+1),[],1), ...
        matrix(:), 100*matrix(:)/duration, 'VariableNames', ...
        {'Motor','RPM_Lower','RPM_Upper','TorqueLower_Nm','TorqueUpper_Nm', ...
        'Dwell_s','TimeFraction_pct'});
    torqueDwell = sum(matrix,1)';
    torqueTables{k} = table(repmat(motors(k),numel(torqueDwell),1), ...
        torqueEdges(1:end-1)',torqueEdges(2:end)',torqueDwell, ...
        100*torqueDwell/duration, 'VariableNames', ...
        {'Motor','TorqueLower_Nm','TorqueUpper_Nm','Dwell_s','TimeFraction_pct'});
end
jointSpectrum = vertcat(jointTables{:});
torqueDistribution = vertcat(torqueTables{:});
summary = table(motors',repmat(duration,4,1),repmat(numel(time),4,1), ...
    min(torque,[],1)',max(torque,[],1)', ...
    (sum(weights.*torque,1)/duration)', ...
    sqrt(sum(weights.*torque.^2,1)/duration)', ...
    min(rpm,[],1)',max(rpm,[],1)', ...
    (sum(weights.*rpm,1)/duration)', ...
    min(power,[],1)'/1000,max(power,[],1)'/1000, ...
    sum(weights.*max(power,0),1)'/3600, ...
    -sum(weights.*min(power,0),1)'/3600, ...
    sum(weights.*abs(rpm)/60,1)', ...
    100*sum(weights.*(power>0),1)'/duration, ...
    100*sum(weights.*(power<0),1)'/duration, ...
    100*sum(weights.*(power==0),1)'/duration, ...
    'VariableNames', {'Motor','Duration_s','SampleCount','MinTorque_Nm', ...
    'MaxTorque_Nm','MeanTorque_Nm','RMSTorque_Nm','MinSpeed_rpm','MaxSpeed_rpm', ...
    'MeanSpeed_rpm','MinMechanicalPower_kW','MaxMechanicalPower_kW', ...
    'MotoringMechanicalEnergy_Wh','GeneratingMechanicalEnergy_Wh', ...
    'AbsoluteShaftRevolutions','MotoringTime_pct','GeneratingTime_pct','ZeroPowerTime_pct'});

metadata = struct('SourceFile',sourceFile, 'SourceSchemaVersion',result.SchemaVersion, ...
    'MotorOrder',motors,'TorqueSource',"Powertrain.MotorTorqueActual", ...
    'SpeedSource',"Powertrain.MotorSpeed",'PowerDefinition',"torque_Nm * speed_rad_s", ...
    'TimeRange_s',[time(1),time(end)],'SampleCount',numel(time), ...
    'SampleStepRange_s',[min(step),max(step)], ...
    'DwellMethod',"Trapezoidal nodal weights from original nonuniform time vector", ...
    'BinConvention',"Left closed, right open; final bin includes right edge", ...
    'RPMBinWidth',options.RPMBinWidth,'TorqueBinWidth_Nm',options.TorqueBinWidth, ...
    'OperatingMode',"Mechanical power >0: motoring; <0: generating; =0: zero power", ...
    'Processing',"All original samples retained; signed speed/torque; no filtering or resampling");
if isfield(result,'Meta')
    for name = ["Event","ScenarioID","Valid","Completed","Notes"]
        if isfield(result.Meta,name), metadata.(name) = result.Meta.(name); end
    end
end
if isfield(result.Powertrain,'MotorMechanicalPower') && ...
        ~isempty(result.Powertrain.MotorMechanicalPower)
    loggedPower = requireMotorData(result.Powertrain,"MotorMechanicalPower",numel(time));
    metadata.LoggedPowerMaxDifference_W = max(abs(loggedPower-power),[],'all');
end

spectrum = struct('Metadata',metadata,'TimeHistory',history,'MotorDuty',motorDuty, ...
    'RPMEdges',rpmEdges,'TorqueEdges_Nm',torqueEdges,'Dwell_s',dwell, ...
    'JointSpectrum',jointSpectrum,'TorqueDistribution',torqueDistribution,'Summary',summary);
outputFolder = options.OutputFolder;
if strlength(outputFolder)==0
    outputFolder = fullfile(fileparts(sourceFile),'motor_load_spectrum');
end
if ~isfolder(outputFolder), mkdir(outputFolder); end
spectrum.OutputFolder = outputFolder;
% 17 digits preserve original solver timestamps and double precision in CSV.
writeNumericCSV(history, fullfile(outputFolder,'motor_load_timeseries.csv'));
writetable(jointSpectrum,fullfile(outputFolder,'motor_load_spectrum.csv'),'Encoding','UTF-8');
writetable(torqueDistribution,fullfile(outputFolder,'motor_torque_distribution.csv'),'Encoding','UTF-8');
writetable(summary,fullfile(outputFolder,'motor_load_summary.csv'),'Encoding','UTF-8');
writestruct(metadata,fullfile(outputFolder,'metadata.json'));
save(fullfile(outputFolder,'motor_load_spectrum.mat'),'spectrum','-v7.3');
if options.SavePlots
    saveSpectrumPlots(spectrum,torque,rpm,power);
end
end

function values = requireMotorData(group,name,sampleCount)
assert(isfield(group,name) && ~isempty(group.(name)), ...
    "FSAE:MotorSpectrum:SignalMissing", "Missing Powertrain.%s.",name);
values = double(group.(name));
assert(isequal(size(values),[sampleCount,4]) && all(isfinite(values),'all') && isreal(values), ...
    "FSAE:MotorSpectrum:SignalInvalid", ...
    "Powertrain.%s must be a finite real N-by-4 array.",name);
end

function edges = makeEdges(values,width)
low = floor(min(values,[],'all')/width)*width;
high = ceil(max(values,[],'all')/width)*width;
if high<=low, high=low+width; end
edges = low:width:high;
end

function writeNumericCSV(data,file)
header = strjoin(string(data.Properties.VariableNames),",");
rows = join(compose("%.17g",table2array(data)),",",2);
writelines([header;rows],file,'Encoding','UTF-8');
end

function saveSpectrumPlots(spectrum,torque,rpm,power)
folder = spectrum.OutputFolder;
[~,runName] = fileparts(fileparts(spectrum.Metadata.SourceFile));
motors = spectrum.Metadata.MotorOrder;
figHistory = figure('Visible','off','Theme','light','Position',[100,100,1200,850]);
historyCleanup = onCleanup(@() closeFigureIfGraphics(figHistory));
layout = tiledlayout(figHistory,3,1,'TileSpacing','compact','Padding','compact');
signals = {torque,rpm,power/1000};
labels = ["Motor shaft torque (N m)","Motor speed (rpm)","Mechanical power (kW)"];
for k = 1:3
    ax = nexttile(layout);
    plot(ax,spectrum.TimeHistory.Time_s,signals{k},'LineWidth',0.8);
    grid(ax,'on'); ylabel(ax,labels(k));
    xlim(ax,spectrum.Metadata.TimeRange_s);
    if k==1, legend(ax,motors,'Location','eastoutside'); end
    if k==3, xlabel(ax,'Time (s)'); end
end
title(layout,runName + " | original motor load histories",'Interpreter','none');
exportgraphics(figHistory,fullfile(folder,'motor_load_history.png'),'Resolution',160);
clear historyCleanup

figSpectrum = figure('Visible','off','Theme','light','Position',[100,100,1200,800]);
spectrumCleanup = onCleanup(@() closeFigureIfGraphics(figSpectrum));
layout = tiledlayout(figSpectrum,2,2,'TileSpacing','compact','Padding','compact');
rpmCenters = (spectrum.RPMEdges(1:end-1)+spectrum.RPMEdges(2:end))/2;
torqueCenters = (spectrum.TorqueEdges_Nm(1:end-1)+spectrum.TorqueEdges_Nm(2:end))/2;
pct = 100*spectrum.Dwell_s/diff(spectrum.Metadata.TimeRange_s);
maximum = max(pct,[],'all');
for k = 1:4
    ax = nexttile(layout);
    imagesc(ax,rpmCenters,torqueCenters,pct(:,:,k)');
    ax.YDir = 'normal'; ax.FontSize=11;
    xlabel(ax,'Signed motor speed (rpm)'); ylabel(ax,'Signed shaft torque (N m)');
    title(ax,motors(k)); clim(ax,[0,max(maximum,eps)]);
    cb = colorbar(ax); cb.Label.String = 'Time in bin (%)';
end
colormap(figSpectrum,parula);
title(layout,runName + " | time-weighted motor duty spectrum",'Interpreter','none');
exportgraphics(figSpectrum,fullfile(folder,'motor_load_spectrum.png'),'Resolution',160);
clear spectrumCleanup
end

function closeFigureIfGraphics(fig)
if ~isempty(fig) && isgraphics(fig)
    close(fig);
end
end
