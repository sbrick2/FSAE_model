function outcomes = continueDriverTrackPlans(options)
%CONTINUEDRIVERTRACKPLANS Continue budget-limited plans without relaxing gates.
% Keep every seed and terminal plan in the comparison folder. Only the
% production planner can accept and populate its own context-keyed cache.
arguments
    options.OutputFolder (1,1) string
    options.Tracks (1,:) string = ["autocross","fsg2026","endurance"]
    options.MaximumSolveSeconds (1,1) double {mustBePositive} = Inf
end
root=string(fileparts(fileparts(fileparts(mfilename('fullpath')))));
addpath(genpath(fullfile(root,'scripts')),genpath(fullfile(root,'models')), ...
    genpath(fullfile(root,'scenarios')),fullfile(root,'data'),fullfile(root,'suspension_geometry'));
folder=fullfile(options.OutputFolder,'planning_continuation');
if ~isfolder(folder),mkdir(folder);end
outcomes=struct([]);
attempts=struct([]);
historyFile=fullfile(folder,'continuation_results.mat');
if isfile(historyFile)
    previous=load(historyFile);
    if isfield(previous,'attempts'),attempts=previous.attempts;else,attempts=previous.outcomes;end
end
dictionary=Simulink.data.dictionary.open(fullfile(root,'data','VehicleData.sldd'));
cleanup=onCleanup(@()close(dictionary));section=getSection(dictionary,'Design Data');
parameters=struct;
for group=["Vehicle","Tire","Aero","Powertrain","Battery","Brake", ...
        "Vehicle10DOFSuspension","Vehicle10DOFInitialState"]
    parameters.(group)=getValue(getEntry(section,group));
end
for track=options.Tracks
    cfg=createLapSimulationConfig();
    cfg.Driver.Model="adaptive_autocross";cfg.Vehicle.DynamicsModel="10DOF";
    cfg.Driver.MinimumTimeMaximumSolveSeconds=options.MaximumSolveSeconds;
    cfg.Track.Name=track;cfg.Track.DataFolder=fullfile(options.OutputFolder,'trackdata');
    cfg.Visualization.Enabled=false;
    row=struct('Track',track,'Accepted',false,'ContextSignature',"", ...
        'SeedSource',"", ...
        'MaximumSolveSeconds',options.MaximumSolveSeconds,'SolveSeconds',NaN, ...
        'TotalWallSeconds',NaN,'PlanningCacheHit',false, ...
        'ConstraintViolation',NaN,'FirstOrderOptimality',NaN,'Time',NaN, ...
        'ErrorIdentifier',"",'ErrorMessage',"");
    try
        physical=applySuspensionKinematicsConfig(parameters,cfg);
        physical=completeMechanicalDriverParameters(physical,root);
        scenario=createLapScenario(cfg);
        lineDriver=cfg.Driver;
        lineDriver.CGToFrontAxle=numeric(physical.Vehicle.CGToFrontAxle);
        lineDriver.CGToRearAxle=numeric(physical.Vehicle.Wheelbase)-lineDriver.CGToFrontAxle;
        lineDriver.FrontHalfEnvelope=0.5*numeric(physical.Vehicle.TrackFront)+0.5*cfg.Driver.TireSectionWidth;
        lineDriver.RearHalfEnvelope=0.5*numeric(physical.Vehicle.TrackRear)+0.5*cfg.Driver.TireSectionWidth;
        [scenario.Track,scenario.RacingLineMetadata]=planAdaptiveRacingLine(scenario.Track,lineDriver);
        plannerCfg=cfg;
        plannerCfg.SpeedPlanner.ConstraintScale=cfg.Driver.GGVConstraintScale;
        plannerCfg.SpeedPlanner.ReferenceMaximumSpeed=cfg.Driver.MaximumSpeed;
        plannerCfg.SpeedPlanner.ReferenceMaximumAcceleration=cfg.Driver.MaximumAcceleration;
        plannerCfg.SpeedPlanner.ReferencePlanningDeceleration=cfg.Driver.PlanningDeceleration;
        plannerCfg.SpeedPlanner.ReferenceLateralAccelerationLimit=cfg.Driver.LateralAccelerationLimit;
        plannerCfg.SpeedPlanner.ReferenceSpeedSafetyFactor=1;
        [scenario,~]=applyGGVReferenceSpeed(scenario,physical,plannerCfg);
        p=configureMechanicalActuatorPrediction(physical,scenario.Environment,cfg.Driver);
        [~,codeReport]=ensureMechanicalDriverActuatorStage(p);
        context=struct('X',scenario.Track.X,'Y',scenario.Track.Y, ...
            'Heading',scenario.Track.Heading,'Curvature',scenario.Track.Curvature, ...
            'Left',scenario.Track.LeftHalfWidth,'Right',scenario.Track.RightHalfWidth, ...
            'Length',scenario.Track.Length,'Prediction',p,'Laps',max(1,double(scenario.NumberOfLaps)), ...
            'InitialState',scenario.InitialState,'SourceSignature',codeReport.PlanSignature);
        digest=java.security.MessageDigest.getInstance('SHA-256');digest.update(uint8(jsonencode(context)));
        signature=lower(reshape(dec2hex(typecast(digest.digest(),'uint8'),2).',1,[]));
        row.ContextSignature=string(signature);
        cacheFolder=fullfile(root,'cache','mechanical_driver','plans');
        acceptedFile=fullfile(cacheFolder,string(signature)+'.mat');
        failedFile=fullfile(cacheFolder,string(signature)+'.failed.mat');
        seed=struct();
        if ~isfile(acceptedFile)
            candidates=string(failedFile);
            snapshots=dir(fullfile(options.OutputFolder,'planning_initial_attempts','*.mat'));
            for k=1:numel(snapshots)
                candidates(end+1)=fullfile(snapshots(k).folder,snapshots(k).name); %#ok<AGROW>
            end
            for candidateFile=candidates
                if ~isfile(candidateFile),continue;end
                previous=load(candidateFile,'plan');candidate=previous.plan;
                if ~strcmp(candidate.ContextSignature,signature),continue;end
                if ~isfield(seed,'Station') || candidate.ConstraintViolation<seed.ConstraintViolation
                    seed=candidate;row.SeedSource=candidateFile;
                end
            end
        end
        if isfield(seed,'Station')
            assert(strcmp(seed.ContextSignature,signature), ...
                'FSAE:DriverComparison:SeedContext','Stored seed does not match the physical planning context.');
            assert(isequal(seed.Station,mechanicalDriverShootingNodes(scenario.Track,4,scenario.NumberOfLaps)), ...
                'FSAE:DriverComparison:SeedMesh','Stored seed does not match the current shooting mesh.');
            plan=seed;save(fullfile(folder,track+'_seed.mat'),'plan');
        end
        save(fullfile(folder,track+'_context.mat'),'cfg','scenario','physical','signature','options');
        writeStatus(folder,struct('State','running','Track',track,'Signature',signature, ...
            'ProcessId',matlabProcessID,'StartedAt',string(datetime('now'))));
        fprintf('CONTINUATION START %s signature=%s warm=%d\n',track,signature,isfield(seed,'Station'));
        wall=tic;
        [prepared,~]=prepareMechanicalDriverScenario(scenario,physical,cfg,InitialPlan=seed);
        plan=prepared.MechanicalMinimumTimePlan;row.Accepted=plan.Accepted;
        row.TotalWallSeconds=toc(wall);row.SolveSeconds=plan.SolveSeconds;
        row.PlanningCacheHit=plan.CacheHit;row.ConstraintViolation=plan.ConstraintViolation;
        row.FirstOrderOptimality=plan.FirstOrderOptimality;row.Time=plan.Time;
        save(fullfile(folder,track+'_accepted.mat'),'plan');
    catch exception
        row.ErrorIdentifier=string(exception.identifier);row.ErrorMessage=string(exception.message);
        if exist('wall','var'),row.TotalWallSeconds=toc(wall);end
        if exist('failedFile','var') && isfile(failedFile)
            terminal=load(failedFile,'plan');plan=terminal.plan;
            row.ConstraintViolation=plan.ConstraintViolation;
            row.FirstOrderOptimality=plan.FirstOrderOptimality;row.Time=plan.Time;
            row.SolveSeconds=plan.SolveSeconds;
            save(fullfile(folder,track+'_terminal.mat'),'plan');
        end
        fid=fopen(fullfile(folder,track+'_error.txt'),'w');
        fprintf(fid,'%s',getReport(exception,'extended','hyperlinks','off'));fclose(fid);
    end
    clear wall failedFile
    if isempty(outcomes),outcomes=row;else,outcomes(end+1)=row;end %#ok<AGROW>
    if isempty(attempts),attempts=row;else,attempts(end+1)=row;end %#ok<AGROW>
    save(fullfile(folder,'continuation_results.mat'),'outcomes','attempts','options');
    writetable(struct2table(outcomes),fullfile(folder,'continuation_summary.csv'));
    writetable(struct2table(attempts),fullfile(folder,'continuation_attempts.csv'));
    fprintf('CONTINUATION END %s accepted=%d residual=%.4g optimality=%.4g seconds=%.3f error=%s\n', ...
        track,row.Accepted,row.ConstraintViolation,row.FirstOrderOptimality,row.SolveSeconds,row.ErrorMessage);
end
writeStatus(folder,struct('State','finished','Accepted',sum([outcomes.Accepted]), ...
    'Total',numel(outcomes),'FinishedAt',string(datetime('now'))));
end

function value=numeric(value)
if isstruct(value) && isfield(value,'Value'),value=value.Value;end
value=double(value);
end

function writeStatus(folder,status)
fid=fopen(fullfile(folder,'status.json'),'w','n','UTF-8');
cleanup=onCleanup(@()fclose(fid));fprintf(fid,'%s',jsonencode(status,PrettyPrint=true));
end
