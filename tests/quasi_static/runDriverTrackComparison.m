function summary = runDriverTrackComparison(options)
%RUNDRIVERTRACKCOMPARISON Exercise the three production drivers on both plants.
% Each case uses runLapSimulation, saves its complete normalized result, and
% keeps qualification failures visible. Resume skips successful cases only.
arguments
    options.Tracks (1,:) string = ["acceleration","skidpad","autocross","fsg2026","endurance"]
    options.Drivers (1,:) string = ["reference_speed","ltv_mpc","adaptive_autocross"]
    options.DynamicsModels (1,:) string = ["7DOF","10DOF"]
    options.OutputFolder (1,1) string = ""
    options.RunUnitTests (1,1) logical = true
    options.RunSmokeTests (1,1) logical = true
    options.RunFullEvents (1,1) logical = true
    options.SmokeTracks (1,:) string = "acceleration"
    options.SmokeDurationSeconds (1,1) double {mustBePositive} = 1
    options.MaximumPlanningSeconds (1,1) double {mustBePositive} = 600
    options.SampleDistance (1,1) double {mustBePositive} = 0.5
    options.RunKeys (1,:) string = strings(1,0)
    options.RerunKeys (1,:) string = strings(1,0)
end
root = string(fileparts(fileparts(fileparts(mfilename('fullpath')))));
addpath(genpath(fullfile(root,'scripts')));
addpath(genpath(fullfile(root,'models')));
addpath(genpath(fullfile(root,'scenarios')));
addpath(fullfile(root,'data'),fullfile(root,'suspension_geometry'));
folder = options.OutputFolder;
if strlength(folder)==0
    folder=fullfile(root,'results','driver_comparison',string(datetime('now','Format','yyyyMMdd_HHmmss')));
end
if ~isfolder(folder),mkdir(folder);end
writeJson(fullfile(folder,'worker.json'),struct('ProcessId',matlabProcessID, ...
    'StartedAt',string(datetime('now'))));
figureVisibility=get(groot,'defaultFigureVisible');
appVisibility=getenv('FSAE_SIMULATION_APP_VISIBLE');
visibilityCleanup=onCleanup(@()restorePresentation(figureVisibility,appVisibility));
set(groot,'defaultFigureVisible','off');
setenv('FSAE_SIMULATION_APP_VISIBLE','off');
diary(fullfile(folder,'runner.log'));
diaryCleanup=onCleanup(@()diary('off'));
inputTracks=options.Tracks(:);
if options.RunSmokeTests
    inputTracks=unique([inputTracks;options.SmokeTracks(:)],'stable');
end
inputFiles=[fullfile(root,'data','VehicleData.sldd'); ...
    fullfile(root,'trackdata',inputTracks+'.mat')];
before=inputHashes(inputFiles);
backupFolder=fullfile(folder,'input_backups');
if ~isfolder(backupFolder)
    mkdir(backupFolder);
    for k=1:numel(inputFiles)
        [~,name,ext]=fileparts(inputFiles(k));
        copyfile(inputFiles(k),fullfile(backupFolder,name+ext));
    end
    writeJson(fullfile(folder,'input_hashes_before.json'),before);
end
trackFolder=fullfile(folder,'trackdata');
if ~isfolder(trackFolder)
    mkdir(trackFolder);
end
for track=inputTracks.'
    if ~isfile(fullfile(trackFolder,track+'.mat'))
        copyfile(fullfile(root,'trackdata',track+'.mat'),fullfile(trackFolder,track+'.mat'));
    end
end
[~,revision]=system('git -C "'+root+'" rev-parse HEAD');
manifest=struct('Options',options, ...
    'Revision',strtrim(revision),'MATLABVersion',version, ...
    'StartedAt',string(datetime('now','Format','yyyy-MM-dd HH:mm:ss')));
writeJson(fullfile(folder,'run_manifest_'+string(datetime('now','Format','yyyyMMdd_HHmmss_SSS'))+'.json'),manifest);
if ~isfile(fullfile(folder,'run_manifest.json'))
    writeJson(fullfile(folder,'run_manifest.json'),manifest);
end
if options.RunUnitTests
    testFiles=["LTVMPCDriverTest","ReferenceDriverConfigurationTest", ...
        "AdaptiveAutocrossRoutingTest","MechanicalActuatorDriverTest", ...
        "LapCompletionTest","LapResultCollectionTest", ...
        "AdaptiveAutocrossQualificationTest","ReferenceSpeedQualificationTest"];
    testResults=runtests(fullfile(root,'tests','quasi_static',testFiles+'.m'));
    save(fullfile(folder,'unit_test_results.mat'),'testResults');
    testSummary=struct('Total',numel(testResults),'Passed',sum([testResults.Passed]), ...
        'Failed',sum([testResults.Failed]),'Incomplete',sum([testResults.Incomplete]));
    writeJson(fullfile(folder,'unit_test_summary.json'),testSummary);
    disp(testSummary);
    for test=testResults([testResults.Failed] | [testResults.Incomplete])
        fprintf('TEST FAILURE %s\n',test.Name);
        disp(test.Details.DiagnosticRecord);
    end
    assert(isequal(before,inputHashes(inputFiles)), ...
        'FSAE:DriverComparison:InputChanged','Unit tests changed production inputs. Backups retained.');
end
rows=struct([]);
checkpoint=fullfile(folder,'comparison_checkpoint.mat');
if isfile(checkpoint)
    saved=load(checkpoint,'rows');rows=saved.rows;
end
phases=strings(1,0);
if options.RunSmokeTests,phases(end+1)="smoke";end
if options.RunFullEvents,phases(end+1)="full";end
for phase=phases
    tracks=options.Tracks;
    if phase=="smoke",tracks=options.SmokeTracks;end
    for track=tracks
        for driver=options.Drivers
            for dynamics=options.DynamicsModels
                key=phase+'_'+track+'_'+driver+'_'+dynamics;
                if ~isempty(options.RunKeys) && ~any(options.RunKeys==key),continue;end
                prior=[];
                if ~isempty(rows),prior=find(string({rows.Key})==key,1,'last');end
                if ~isempty(prior) && rows(prior).Passed && ~any(options.RerunKeys==key)
                    fprintf('RESUME %s\n',key);continue
                end
                cfg=createLapSimulationConfig();
                cfg.Track.Name=track;cfg.Track.DataFolder=trackFolder;
                cfg.Track.SampleDistance=options.SampleDistance;
                cfg.Driver.Model=driver;cfg.Vehicle.DynamicsModel=dynamics;
                cfg.Driver.MinimumTimeMaximumSolveSeconds=options.MaximumPlanningSeconds;
                cfg.Visualization.Enabled=false;cfg.Output.SaveFinalTrackView=false;
                cfg.Output.ResultsRoot=fullfile(folder,'runs');cfg.Output.RunName=key;
                row=emptyRow(key,phase,track,driver,dynamics);
                writeJson(fullfile(folder,'status.json'),struct('State','running', ...
                    'Case',key,'CompletedAttempts',numel(rows),'StartedAt',string(datetime('now'))));
                fprintf('\nCASE START %s\n',key);wall=tic;
                try
                    if phase=="smoke"
                        cfg.Simulation.StopTime=options.SmokeDurationSeconds;
                    else
                        scenario=createLapScenario(cfg);
                        parameters=readParameters(root);
                        parameters=applySuspensionKinematicsConfig(parameters,cfg);
                        [~,speedPlan]=applyGGVReferenceSpeed(scenario,parameters,cfg);
                        cfg.Simulation.StopTime=max(20,2*speedPlan.Metadata.PredictedLapTime+10);
                    end
                    [result,scenario,output]=executeCase(root,cfg,folder,key);
                    row=measureResult(row,result,scenario,output);
                    if phase=="smoke"
                        row.Passed=isempty(result.Meta.NonFiniteSignals) && ...
                            isempty(result.Meta.DimensionIssues) && ...
                            isempty(result.Meta.MissingTopLevelOutputs) && ...
                            row.MaximumSpeed>1 && row.MaximumEnvelopeViolation<=1e-9;
                    else
                        row.Passed=row.Valid && row.Completed;
                    end
                catch exception
                    row.ErrorIdentifier=string(exception.identifier);
                    row.ErrorMessage=string(exception.message);
                    fid=fopen(fullfile(folder,key+'_error.txt'),'w');
                    fprintf(fid,'%s',getReport(exception,'extended','hyperlinks','off'));fclose(fid);
                end
                row.TotalWallSeconds=toc(wall);
                if isempty(rows),rows=row;else,rows(end+1)=row;end %#ok<AGROW>
                save(checkpoint,'rows','options');
                summary=struct2table(rows);
                writetable(summary,fullfile(folder,'comparison_summary.csv'));
                writeJson(fullfile(folder,'comparison_summary.json'),rows);
                fprintf('CASE END %s passed=%d completed=%d lap=%.3f wall=%.3f error=%s\n', ...
                    key,row.Passed,row.Completed,row.LapTime,row.TotalWallSeconds,row.ErrorMessage);
                after=inputHashes(inputFiles);
                assert(isequal(before,after),'FSAE:DriverComparison:InputChanged', ...
                    'Production dictionary or track inputs changed. Backups were retained; no automatic restore.');
            end
        end
    end
end
summary=struct2table(rows);
writeJson(fullfile(folder,'input_hashes_after.json'),inputHashes(inputFiles));
writeJson(fullfile(folder,'status.json'),struct('State','finished', ...
    'CompletedAttempts',height(summary),'Passed',sum(summary.Passed), ...
    'Failed',sum(~summary.Passed),'FinishedAt',string(datetime('now'))));
disp(summary(:,{'Key','Passed','Completed','LapTime','MaximumEnvelopeViolation','TotalWallSeconds'}));
end

function [result,scenario,output]=executeCase(root,cfg,folder,key)
result=struct();scenario=struct();output=struct();simulationOutput=[];
FSAE_GUI_RUN_CONFIG=cfg; %#ok<NASGU>
FSAE_GUI_PROGRESS_FCN=@(step,message)writeJson(fullfile(folder,'progress.json'), ...
    struct('Case',key,'Step',step,'Message',message,'UpdatedAt',string(datetime('now')))); %#ok<NASGU>
run(fullfile(root,'simulation','time_domain_closed_loop','simulation','runLapSimulation.m'));
if ~isfield(result.Meta,'ExecutedSimulationSeconds')
    result.Meta.ExecutedSimulationSeconds=double(simulationOutput.tout(end));
end
save(output.ResultFile,'result','-v7.3');
end

function parameters=readParameters(root)
dictionary=Simulink.data.dictionary.open(fullfile(root,'data','VehicleData.sldd'));
cleanup=onCleanup(@()close(dictionary));section=getSection(dictionary,'Design Data');
parameters=struct;
for group=["Vehicle","Tire","Aero","Powertrain","Battery","Brake", ...
        "Vehicle10DOFSuspension","Vehicle10DOFInitialState"]
    parameters.(group)=getValue(getEntry(section,group));
end
end

function row=emptyRow(key,phase,track,driver,dynamics)
row=struct('Key',key,'Phase',phase,'Track',track,'Driver',driver,'DynamicsModel',dynamics, ...
    'Passed',false,'Valid',false,'Completed',false,'LapTime',NaN,'TrackLength',NaN, ...
    'MaximumEnvelopeViolation',NaN,'MinimumEnvelopeClearance',NaN, ...
    'LateralErrorRMS',NaN,'MaximumLateralError',NaN,'SpeedErrorRMS',NaN, ...
    'MaximumSpeed',NaN,'SteeringRateRMS',NaN,'FallbackFraction',NaN, ...
    'PredictionFeasibleFraction',NaN,'SimulationWallSeconds',NaN, ...
    'SolverExecutionSeconds',NaN,'ExecutedSimulationSeconds',NaN,'InitializationSeconds',NaN, ...
    'PlanningSeconds',NaN,'PlanningCacheHit',false,'TotalWallSeconds',NaN, ...
    'ResultFile',"",'FailedChecks',"",'ErrorIdentifier',"",'ErrorMessage',"");
end

function row=measureResult(row,result,scenario,output)
row.Valid=result.Meta.Valid;row.Completed=result.Meta.Completed;
row.LapTime=result.Metrics.LapTime;row.TrackLength=scenario.Track.Length;
row.MaximumEnvelopeViolation=result.Metrics.MaximumVehicleEnvelopeViolation;
row.MinimumEnvelopeClearance=result.Metrics.MinimumVehicleEnvelopeClearance;
row.LateralErrorRMS=timeRMS(result.Time,result.Track.LateralError);
row.MaximumLateralError=max(abs(result.Track.LateralError));
row.SpeedErrorRMS=timeRMS(result.Time,result.Vehicle.Ux-result.Track.ReferenceSpeed);
row.MaximumSpeed=max(result.Vehicle.Speed);
rates=diff(result.Wheel.SteerAngle)./diff(result.Time);
row.SteeringRateRMS=sqrt(sum(mean(rates.^2,2).*diff(result.Time))/ ...
    (result.Time(end)-result.Time(1)));
row.SimulationWallSeconds=result.Meta.SimulationWallSeconds;
row.SolverExecutionSeconds=result.Meta.SolverExecutionSeconds;
row.ExecutedSimulationSeconds=result.Meta.ExecutedSimulationSeconds;
row.InitializationSeconds=result.Meta.SimulationInitializationSeconds;
row.ResultFile=output.ResultFile;
if isfield(result,'DriverDebug') && isfield(result.DriverDebug,'FallbackActive') && ~isempty(result.DriverDebug.FallbackActive)
    row.FallbackFraction=timeMean(result.Time,result.DriverDebug.FallbackActive);
    row.PredictionFeasibleFraction=timeMean(result.Time,result.DriverDebug.PredictionFeasible);
end
if isfield(scenario,'MechanicalMinimumTimePlan')
    row.PlanningSeconds=scenario.MechanicalMinimumTimePlan.SolveSeconds;
    row.PlanningCacheHit=scenario.MechanicalMinimumTimePlan.CacheHit;
end
for field=["AdaptiveQualificationFailedChecks","ReferenceQualificationFailedChecks"]
    if isfield(result.Meta,field)
        row.FailedChecks=strjoin(string(result.Meta.(field)),', ');
    end
end
end

function value=timeRMS(time,data)
value=sqrt(timeMean(time,double(data).^2));
end

function value=timeMean(time,data)
value=trapz(double(time),double(data))/(time(end)-time(1));
end

function hashes=inputHashes(files)
hashes=struct('File',{},'SHA256',{});
for k=1:numel(files)
    fid=fopen(files(k),'rb');assert(fid>=0,'Cannot read input %s.',files(k));
    bytes=fread(fid,Inf,'*uint8');fclose(fid);
    digest=java.security.MessageDigest.getInstance('SHA-256');digest.update(bytes);
    value=lower(string(reshape(dec2hex(typecast(digest.digest(),'uint8'),2).',1,[])));
    hashes(k)=struct('File',files(k),'SHA256',value);
end
end

function writeJson(path,value)
temporary=path+'.tmp';fid=fopen(temporary,'w','n','UTF-8');
assert(fid>=0,'Cannot write %s.',temporary);
fprintf(fid,'%s',jsonencode(value,PrettyPrint=true));fclose(fid);
movefile(temporary,path,'f');
end

function restorePresentation(figureVisibility,appVisibility)
set(groot,'defaultFigureVisible',figureVisibility);
setenv('FSAE_SIMULATION_APP_VISIBLE',appVisibility);
end
