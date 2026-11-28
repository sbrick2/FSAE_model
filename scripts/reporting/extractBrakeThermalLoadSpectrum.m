function spectrum = extractBrakeThermalLoadSpectrum(sourceFile, options)
%EXTRACTBRAKETHERMALLOADSPECTRUM Export four-wheel friction brake/rotor loads.
%   S = EXTRACTBRAKETHERMALLOADSPECTRUM(FILE, InnerDiameter_mm=148,
%   OuterDiameter_mm=196, DiscHeatFraction=0.9) retains the saved timestamps
%   and exports torque, wheel speed, friction power, energy and two-column
%   ANSYS Heat Flux tables. Wheel order is [FL FR RL RR]. Diameters and heat
%   fraction accept either a scalar or four values in that order.
%
%   The current VehiclePlant/VehiclePlant10DOF subtracts B*tanh(g*omega)
%   from wheel drive torque, with g=effective tire radius/low-speed epsilon.
%   This function reconstructs that dissipative torque from the logged
%   FrictionBrakeTorqueRequest; it is not a directly measured brake torque.
%   Requests must already satisfy the plant's fixed hydraulic distribution.
%   WheelSpeedSignGain_s defaults to 2 s (0.2 m / 0.1 m/s); a historical
%   parameter snapshot is not assumed. No regen power is included.
%
%   Uniform circumferential flux is applied to BOTH friction rings:
%   q = beta * B * tanh(g*abs(omega)) * abs(omega) / (2*A_one_face).
%   This models average ring heating, not a moving pad or local hot spots.
%   HeatedAreaPerFace_mm2 can override the ideal annulus area for slots/holes.
%   OutputFolder defaults to <source folder>/brake_thermal_load_spectrum.
%   ANSYSMinimumTimeStep_s (default 1e-6 s) separates near-duplicate solver
%   timestamps by moving earlier points slightly earlier; load values stay
%   unchanged. Original timestamps remain in TimeHistory. Energy is checked.
%   No filtering, smoothing, fatigue counting or lap repetition is applied.

arguments
    sourceFile (1,1) string
    options.OutputFolder (1,1) string = ""
    options.InnerDiameter_mm {mustBeNumeric,mustBeReal,mustBeFinite,mustBeNonnegative} = 148
    options.OuterDiameter_mm {mustBeNumeric,mustBeReal,mustBeFinite,mustBePositive} = 196
    options.DiscHeatFraction {mustBeNumeric,mustBeReal,mustBeFinite} = 0.9
    options.HeatedAreaPerFace_mm2 {mustBeNumeric,mustBeReal,mustBeFinite,mustBePositive} = []
    options.WheelSpeedSignGain_s (1,1) {mustBeNumeric,mustBeReal} = NaN
    options.TorqueBinWidth_Nm (1,1) {mustBeNumeric,mustBeReal,mustBeFinite,mustBePositive} = 10
    options.ANSYSMinimumTimeStep_s (1,1) {mustBeNumeric,mustBeReal,mustBeFinite,mustBePositive} = 1e-6
    options.SavePlots (1,1) logical = true
end

[result, sourceFile] = loadLapSimulationResult(sourceFile);
wheelSpeedSignGain = double(options.WheelSpeedSignGain_s);
if isnan(wheelSpeedSignGain)
    wheelSpeedSignGain = 2.0;
    try
        if isfield(result, 'Meta') && isfield(result.Meta, 'Parameters') && ...
                isfield(result.Meta.Parameters, 'Tire')
            tPar = result.Meta.Parameters.Tire;
            if isfield(tPar, 'EffectiveRadius') && isfield(tPar, 'LowSpeedEpsilon')
                rVal = tPar.EffectiveRadius;
                eVal = tPar.LowSpeedEpsilon;
                if isstruct(rVal) && isfield(rVal, 'Value'), rVal = rVal.Value; end
                if isstruct(eVal) && isfield(eVal, 'Value'), eVal = eVal.Value; end
                if isfinite(rVal) && rVal > 0 && isfinite(eVal) && eVal > 0
                    wheelSpeedSignGain = double(rVal) / double(eVal);
                end
            end
        end
    catch exception
        warning("FSAE:BrakeSpectrum:SignGainFallback", ...
            "Could not derive wheel-speed sign gain from result metadata (%s); using default %.3g s.", ...
            exception.message, wheelSpeedSignGain);
    end
end
assert(isfinite(wheelSpeedSignGain) && wheelSpeedSignGain > 0, ...
    'FSAE:BrakeSpectrum:InvalidWheelSpeedSignGain', ...
    'WheelSpeedSignGain_s must be a finite positive scalar.');
time = double(result.Time(:));
assert(numel(time)>=2, 'FSAE:BrakeSpectrum:TooShort', 'At least two timestamps are required.');
n = numel(time);
request = requireWheelSignal(result.Actuator,'FrictionBrakeTorqueRequest',n);
omega = requireWheelSignal(result.Wheel,'Speed',n);
assert(all(request>=0,'all'),'FSAE:BrakeSpectrum:NegativeRequest', ...
    'Friction brake requests must be nonnegative magnitudes.');
inner = expandFour(options.InnerDiameter_mm,'InnerDiameter_mm');
outer = expandFour(options.OuterDiameter_mm,'OuterDiameter_mm');
beta = expandFour(options.DiscHeatFraction,'DiscHeatFraction');
assert(all(outer>inner), 'FSAE:BrakeSpectrum:Diameter', 'Outer diameters must exceed inner diameters.');
assert(all(beta>0 & beta<=1), 'FSAE:BrakeSpectrum:HeatFraction', 'DiscHeatFraction must be in (0,1].');
area = pi/4*(outer.^2-inner.^2);
areaSource = "Ideal annulus from user-provided diameters; two identical friction faces";
if ~isempty(options.HeatedAreaPerFace_mm2)
    area = expandFour(options.HeatedAreaPerFace_mm2,'HeatedAreaPerFace_mm2');
    areaSource = "User-specified net heated area per friction face";
end

% Verify redistribution would leave the logged four-wheel commands unchanged.
% Capacity ratios are inferred from observed maxima, not today's dictionary.
observedMax = max(request,[],1);
if all(observedMax>0)
    reconstructed = sum(request,2).*observedMax/sum(observedMax);
    biasError = max(abs(reconstructed-request),[],'all');
    assert(biasError <= 1e-8*max(observedMax), ...
        'FSAE:BrakeSpectrum:HydraulicBias', ...
        'Requests do not have fixed hydraulic bias; plant torque must be logged explicitly.');
else
    assert(all(request==0,'all'),'FSAE:BrakeSpectrum:HydraulicBias', ...
        'Some wheels never brake; cannot verify fixed hydraulic distribution.');
    biasError = 0;
end
if isfield(result.Actuator,'EnableActuation') && ~isempty(result.Actuator.EnableActuation)
    enabled = logical(result.Actuator.EnableActuation(:));
    assert(numel(enabled)==n,'FSAE:BrakeSpectrum:EnableShape','EnableActuation must be N-by-1.');
    requestApplied = request.*enabled;
    enableSource = "Logged Actuator.EnableActuation";
else
    requestApplied = request;
    enableSource = "Controller gates requests to zero when disabled; EnableActuation is not saved";
end
signedSubtractedTorque = requestApplied.*tanh(wheelSpeedSignGain*omega);
torque = abs(signedSubtractedTorque);
power = signedSubtractedTorque.*omega;
assert(all(power>=0,'all'),'FSAE:BrakeSpectrum:PowerSign','Friction dissipation must be nonnegative.');
commandPower = request.*abs(omega);
discPower = power.*beta;
flux = discPower./(2*area*1e-6); % W/m^2, same value on both faces
energy = cumtrapz(time,power);
discEnergy = cumtrapz(time,discPower);
step = diff(time);
weights = [step(1)/2;(step(1:end-1)+step(2:end))/2;step(end)/2];
duration = time(end)-time(1);
wheelNames = ["FL","FR","RL","RR"];
history = table(time,time-time(1),weights,'VariableNames', ...
    {'TimeOriginal_s','Time_s','DwellWeight_s'});
history.Properties.VariableUnits = {'s','s','s'};
for k=1:4
    values = [request(:,k),torque(:,k),-signedSubtractedTorque(:,k),omega(:,k), ...
        power(:,k),discPower(:,k),flux(:,k),flux(:,k)/1e6,energy(:,k),discEnergy(:,k)];
    names = wheelNames(k)+["_BrakeRequest_Nm","_EffectiveBrakeMagnitude_Nm", ...
        "_SignedWheelBrakeTorque_Nm","_WheelSpeed_rad_s","_FrictionPower_W", ...
        "_DiscHeatPower_W","_HeatFlux_W_m2","_HeatFlux_W_mm2", ...
        "_FrictionEnergy_J","_DiscHeatEnergy_J"];
    part = array2table(values,'VariableNames',names);
    part.Properties.VariableUnits = {'N*m','N*m','N*m','rad/s','W','W','W/m^2','W/mm^2','J','J'};
    history = [history,part]; %#ok<AGROW>
end

summary = table(wheelNames',repmat(duration,4,1),repmat(n,4,1), ...
    observedMax',max(torque,[],1)',max(power,[],1)'/1000, ...
    max(flux,[],1)',max(flux,[],1)'/1e6,energy(end,:)'/1000, ...
    discEnergy(end,:)'/1000,beta',area', ...
    (sum(weights.*torque,1)/duration)',sqrt(sum(weights.*torque.^2,1)/duration)', ...
    (trapz(time,commandPower)-energy(end,:))'/1000, ...
    'VariableNames',{'Wheel','Duration_s','SampleCount','PeakRequest_Nm', ...
    'PeakEffectiveBrake_Nm','PeakFrictionPower_kW','PeakHeatFlux_W_m2', ...
    'PeakHeatFlux_W_mm2','FrictionEnergy_kJ','DiscHeatEnergy_kJ', ...
    'DiscHeatFraction','HeatedAreaPerFace_mm2','MeanEffectiveBrake_Nm', ...
    'RMSEffectiveBrake_Nm','LowSpeedRegularizationEnergyDifference_kJ'});

edges = 0:options.TorqueBinWidth_Nm: ...
    (floor(max(torque,[],'all')/options.TorqueBinWidth_Nm)+1)*options.TorqueBinWidth_Nm;
parts = cell(4,1);
for k=1:4
    samples = table(discretize(torque(:,k),edges),weights, ...
        'VariableNames',{'Bin','Dwell_s'});
    assert(~anymissing(samples),'FSAE:BrakeSpectrum:Bins','Bins must cover all samples.');
    grouped = groupsummary(samples,"Bin","sum","Dwell_s");
    dwell = zeros(numel(edges)-1,1);
    dwell(grouped.Bin) = grouped.sum_Dwell_s;
    parts{k} = table(repmat(wheelNames(k),numel(dwell),1),edges(1:end-1)', ...
        edges(2:end)',dwell,100*dwell/duration,'VariableNames', ...
        {'Wheel','TorqueLower_Nm','TorqueUpper_Nm','Dwell_s','TimeFraction_pct'});
    assert(abs(sum(dwell)-duration)<1e-10*max(1,duration), ...
        'FSAE:BrakeSpectrum:Dwell','Dwell weights must conserve duration.');
end
distribution = vertcat(parts{:});

% Remove zero-load points too close to t=0; retain all original rows in history.
relativeTime = time-time(1);
keep = relativeTime>=options.ANSYSMinimumTimeStep_s;
keep(1) = true;
assert(all(torque(~keep,:)==0,'all') && all(flux(~keep,:)==0,'all'), ...
    'FSAE:BrakeSpectrum:StartupLoad','Cannot remove startup points carrying load.');
ansysTime = relativeTime(keep);
originalANSYSTime = ansysTime;
% Maintain both sides of a control update without duplicate table times.
% Fix the final time, moving the preceding side backwards by microseconds.
for k=numel(ansysTime)-1:-1:2
    ansysTime(k)=min(ansysTime(k),ansysTime(k+1)-options.ANSYSMinimumTimeStep_s);
end
assert(all(diff(ansysTime)>0) && ansysTime(2)>=options.ANSYSMinimumTimeStep_s, ...
    'FSAE:BrakeSpectrum:TimeSpacing','Requested ANSYS time separation cannot fit in this history.');
timeShift = originalANSYSTime-ansysTime;
assert(max(timeShift)<=100*options.ANSYSMinimumTimeStep_s, ...
    'FSAE:BrakeSpectrum:TimeShift','Time shifts exceed 100 spacing increments; inspect original log.');
ansysFlux = flux(keep,:);
recoveredDiscEnergy = trapz(ansysTime,ansysFlux).*(2*area*1e-6);
energyError = recoveredDiscEnergy-discEnergy(end,:);
assert(all(abs(energyError)<=1e-6*max(1,discEnergy(end,:))), ...
    'FSAE:BrakeSpectrum:Energy','ANSYS tables do not conserve the calculated disc energy.');

metadata = struct('SourceFile',sourceFile,'SourceSchemaVersion',result.SchemaVersion, ...
    'WheelOrder',wheelNames,'RequestSource',"Actuator.FrictionBrakeTorqueRequest", ...
    'SpeedSource',"Wheel.Speed (wheel angular speed, not vehicle speed/radius)", ...
    'TorqueSource',"Reconstructed current plant rule from logged request; not directly logged actual torque", ...
    'WheelSpeedSignGain_s',options.WheelSpeedSignGain_s, ...
    'SignGainSource',"Current plant radius/epsilon=0.2/0.1; historical value not saved", ...
    'EnableSource',enableSource,'HydraulicBiasMaxError_Nm',biasError, ...
    'FrictionPowerDefinition',"B*tanh(g*omega)*omega; regenerative motor power excluded", ...
    'FluxDefinition',"beta*FrictionPower/(2*HeatedAreaPerFace); same positive flux on both faces", ...
    'InnerDiameter_mm',inner,'OuterDiameter_mm',outer, ...
    'HeatedAreaPerFace_mm2',area,'AreaSource',areaSource,'HeatedFaceCount',2, ...
    'DiscHeatFraction',beta,'HeatFractionSource',"Engineering assumption authorized by user; not material-calibrated", ...
    'SpatialModel',"Uniform circumferential heating on both annuli; no moving pad/local hot spot resolution", ...
    'TimeRange_s',[time(1),time(end)],'SampleStepRange_s',[min(step),max(step)], ...
    'OriginalSampleCount',n,'ANSYSTableSampleCount',numel(ansysTime), ...
    'RemovedZeroStartupPoints',nnz(~keep),'ANSYSEnergyMaxAbsError_J',max(abs(energyError)), ...
    'ANSYSEnergyMaxRelativeError',max(abs(energyError)./max(1,discEnergy(end,:))), ...
    'ANSYSMinimumTimeStep_s',options.ANSYSMinimumTimeStep_s, ...
    'ANSYSShiftedTimePointCount',nnz(timeShift>0),'ANSYSMaxTimeShift_s',max(timeShift), ...
    'Processing',"Original history retained; zero startup points removed and near-duplicate ANSYS times separated by microseconds; load values unchanged", ...
    'DwellMethod',"Trapezoidal nodal weights; bin occupancy approximation, not fatigue rainflow cycles");
for name=["Event","ScenarioID","Valid","Completed","Notes"]
    if isfield(result.Meta,name), metadata.(name)=result.Meta.(name); end
end
if isfield(result.Config,'Vehicle'), metadata.PlantConfiguration=result.Config.Vehicle; end

folder = options.OutputFolder;
if folder=="", folder=fullfile(fileparts(sourceFile),'brake_thermal_load_spectrum'); end
if ~isfolder(folder), mkdir(folder); end
spectrum = struct('Metadata',metadata,'TimeHistory',history,'Summary',summary, ...
    'TorqueDistribution',distribution,'OutputFolder',folder);
writeNumericCSV(history,fullfile(folder,'brake_load_timeseries.csv'));
writetable(summary,fullfile(folder,'brake_load_summary.csv'),'Encoding','UTF-8');
writetable(distribution,fullfile(folder,'brake_torque_distribution.csv'),'Encoding','UTF-8');
for k=1:4
    writeANSYSTable(ansysTime,ansysFlux(:,k),folder,wheelNames(k)+"_heat_flux_W_m2",'HeatFlux_W_m2');
    writeANSYSTable(ansysTime,ansysFlux(:,k)/1e6,folder,wheelNames(k)+"_heat_flux_W_mm2",'HeatFlux_W_mm2');
    writeANSYSTable(ansysTime,torque(keep,k),folder,wheelNames(k)+"_brake_torque_Nm",'BrakeTorqueMagnitude_Nm');
end
writeNumericCSV(array2table([ansysTime,ansysFlux],'VariableNames', ...
    ["Time_s",wheelNames+"_HeatFlux_W_m2"]),fullfile(folder,'ansys_heat_flux_four_wheels_W_m2.csv'));
writestruct(metadata,fullfile(folder,'metadata.json'));
save(fullfile(folder,'brake_thermal_load_spectrum.mat'),'spectrum','-v7.3');
if options.SavePlots
    [~,runName]=fileparts(fileparts(sourceFile));
    saveLoadPlot(relativeTime,torque,'Effective mechanical brake torque (N m)', ...
        runName+" | friction brake magnitude",fullfile(folder,'mechanical_brake_torque.png'),wheelNames);
    saveLoadPlot(relativeTime,power/1000,'Friction dissipation (kW)', ...
        runName+" | friction power, regen excluded",fullfile(folder,'friction_brake_power.png'),wheelNames);
    saveLoadPlot(relativeTime,flux/1e6,'Heat flux on each face (W/mm^2)', ...
        runName+" | circumferential average | two faces | beta "+join(compose('%.2f',beta),'/'), ...
        fullfile(folder,'ansys_heat_flux.png'),wheelNames);
end
end

function value=expandFour(value,name)
assert(isscalar(value) || (isvector(value) && numel(value)==4), ...
    'FSAE:BrakeSpectrum:ParameterShape','%s must be a scalar or four-wheel vector.',name);
value=double(value(:)');
if isscalar(value), value=repmat(value,1,4); end
end

function value=requireWheelSignal(group,name,n)
assert(isfield(group,name) && ~isempty(group.(name)), ...
    'FSAE:BrakeSpectrum:MissingSignal','Missing %s.',name);
value=group.(name);
assert(isnumeric(value) && isreal(value) && isequal(size(value),[n,4]) && all(isfinite(value),'all'), ...
    'FSAE:BrakeSpectrum:InvalidSignal','%s must be finite, real, numeric N-by-4.',name);
value=double(value);
end

function writeNumericCSV(data,path)
% 17 significant digits preserve distinct solver times and load values.
writelines([strjoin(string(data.Properties.VariableNames),","); ...
    join(compose("%.17g",table2array(data)),",",2)],path,'Encoding','UTF-8');
end

function writeANSYSTable(time,load,folder,stem,valueName)
data=table(time,load,'VariableNames',{'Time_s',char(valueName)});
writeNumericCSV(data,fullfile(folder,stem+'.csv'));
% Header-free tab-separated data for direct paste into Mechanical tables.
writelines(join(compose("%.17g",[time,load]),string(char(9)),2), ...
    fullfile(folder,stem+'.txt'),'Encoding','UTF-8');
end

function saveLoadPlot(time,values,yLabel,titleText,path,names)
fig=figure('Visible','off','Theme','light','Position',[100,100,1400,560]);
cleanup=onCleanup(@() closeFigureIfGraphics(fig));
ax=axes(fig);
lines=plot(ax,time,values,'LineWidth',0.9); %#ok<NASGU>
grid(ax,'on'); xlabel(ax,'Time (s)'); ylabel(ax,yLabel);
title(ax,titleText,'Interpreter','none');
legend(ax,names,'Location','eastoutside');
xlim(ax,[time(1),time(end)]); ax.FontSize=11;
exportgraphics(fig,path,'Resolution',180);
clear cleanup
end

function closeFigureIfGraphics(fig)
if ~isempty(fig) && isgraphics(fig)
    close(fig);
end
end
