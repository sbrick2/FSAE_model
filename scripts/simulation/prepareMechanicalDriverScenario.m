function [scenario,parameters] = prepareMechanicalDriverScenario(scenario,parameters,cfg,options)
%PREPAREMECHANICALDRIVERSCENARIO Solve the mission path/speed/control problem.
arguments
    scenario (1,1) struct
    parameters (1,1) struct
    cfg (1,1) struct
    options.InitialPlan (1,1) struct = struct()
    options.Algorithm (1,1) string {mustBeMember(options.Algorithm,["auto","interior-point","sqp","sparse-sqp"])} = "auto"
end
root=fileparts(fileparts(fileparts(mfilename('fullpath'))));
parameters=completeMechanicalDriverParameters(parameters,root);
p=configureMechanicalActuatorPrediction(parameters,scenario.Environment,cfg.Driver);
[stage,codeReport,batch]=ensureMechanicalDriverActuatorStage(p);
numberOfLaps=max(1,double(scenario.NumberOfLaps));
context=struct('X',scenario.Track.X,'Y',scenario.Track.Y, ...
    'Heading',scenario.Track.Heading,'Curvature',scenario.Track.Curvature, ...
    'Left',scenario.Track.LeftHalfWidth,'Right',scenario.Track.RightHalfWidth, ...
    'Length',scenario.Track.Length,'Prediction',p,'Laps',numberOfLaps, ...
    'InitialState',scenario.InitialState,'SourceSignature',codeReport.PlanSignature);
digest=java.security.MessageDigest.getInstance('SHA-256');digest.update(unicode2native(jsonencode(context,ConvertInfAndNaN=false),'UTF-8'));
signature=lower(reshape(dec2hex(typecast(digest.digest(),'uint8'),2).',1,[]));
plan=struct();found=false;
if isfield(scenario,'MechanicalMinimumTimePlan')
    previous=scenario.MechanicalMinimumTimePlan;
    if isfield(previous,'ContextSignature') && strcmp(previous.ContextSignature,signature) && previous.Accepted
        plan=previous;found=true;
    end
end
cacheFolder=fullfile(root,'cache','mechanical_driver','plans');
cacheFile=fullfile(cacheFolder,[signature,'.mat']);
if ~found && isfile(cacheFile)
    stored=load(cacheFile,'plan');
    candidate=stored.plan;
    if strcmp(candidate.ContextSignature,signature) && candidate.Accepted && ...
        candidate.ExitFlag>0 && candidate.ConstraintViolation<=1e-3 && ...
            candidate.FirstOrderOptimality<=0.05 && ...
            size(candidate.State,1)==22 && size(candidate.Control,1)==6 && ...
            all(isfinite(candidate.State(:))) && all(isfinite(candidate.Control(:))) && ...
            all(diff(candidate.Station)>0)
        plan=candidate;found=true;
    end
end
if ~found
    if ~isfolder(cacheFolder),mkdir(cacheFolder);end
    timer=tic;
    threads=6;maximumSeconds=Inf;
    if isfield(cfg.Driver,'MinimumTimeShootingThreads')
        threads=cfg.Driver.MinimumTimeShootingThreads;
    end
    if isfield(cfg.Driver,'MinimumTimeMaximumSolveSeconds')
        maximumSeconds=cfg.Driver.MinimumTimeMaximumSolveSeconds;
    end
    progressFile=string(fullfile(cacheFolder,[signature,'.progress.jsonl']));
    plan=planMechanicalActuatorMinimumTime(scenario.Track,p,StageFunction=stage,BatchFunction=batch, ...
        ShootingThreads=threads,MaximumSolveSeconds=maximumSeconds, ...
        InitialSpeed=max(0,scenario.InitialState.Ux),NumberOfLaps=numberOfLaps, ...
        InitialPlan=options.InitialPlan,Algorithm=options.Algorithm, ...
        ProgressFile=progressFile,CancelFile=string(fullfile(cacheFolder,[signature,'.cancel'])));
    plan.SolveSeconds=toc(timer);plan.ContextSignature=signature;
    plan.OriginalSolveSeconds=plan.SolveSeconds;
    if plan.Accepted
        if ~isfolder(cacheFolder),mkdir(cacheFolder);end
        save(cacheFile,'plan');
    else
        save(fullfile(cacheFolder,[signature,'.failed.mat']),'plan');
    end
else
    plan.SolveSeconds=0;
end
plan.CodeGeneration=codeReport;plan.CacheHit=found;
assert(plan.Accepted,'FSAE:MechanicalDriver:PlanningFailed', ...
    'Minimum-time planning failed acceptance: exit %d, residual %.3g, optimality %.3g.', ...
    plan.ExitFlag,plan.ConstraintViolation,plan.FirstOrderOptimality);
scenario.MechanicalMinimumTimePlan=plan;
% Retain the dense physical track for boundary projection and use the
% optimized trajectory in replay/reference diagnostics.
s=(0:numel(scenario.Track.X)-1)*scenario.Track.SampleDistance;
state=interp1(plan.Station,plan.State.',s,'linear','extrap').';
offset=reshape(state(1,:),size(scenario.Track.X));
scenario.Track.ReferenceX=scenario.Track.X-offset.*sin(scenario.Track.Heading);
scenario.Track.ReferenceY=scenario.Track.Y+offset.*cos(scenario.Track.Heading);
direction=reshape(state(2,:)+atan2(state(3,:),max(state(5,:),1e-6)),size(scenario.Track.Heading));
scenario.Track.ReferenceHeading=scenario.Track.Heading+direction;
scenario.Track.ReferenceSpeed=reshape(state(5,:),size(scenario.Track.ReferenceSpeed));
scenario.Track.ReferencePathValid=true;
scenario.Track.ReferenceSampleDistance=scenario.Track.SampleDistance;
pathScale=hypot(gradient(scenario.Track.ReferenceX,scenario.Track.SampleDistance), ...
    gradient(scenario.Track.ReferenceY,scenario.Track.SampleDistance));
scenario.Track.ReferenceCurvature=gradient(unwrap(scenario.Track.ReferenceHeading), ...
    scenario.Track.SampleDistance)./max(pathScale,1e-3);
scenario.Track.ReferenceEnvelopeClearance=min( ...
    scenario.Track.LeftHalfWidth-offset,scenario.Track.RightHalfWidth+offset)- ...
    max(p.FrontHalfEnvelope,p.RearHalfEnvelope);
scenario.Track.ReferenceBoundaryCorrectionSign=-sign(offset);
scenario.Track.RacingLineOffset=offset;
scenario.Track.RacingLineX=scenario.Track.ReferenceX;
scenario.Track.RacingLineY=scenario.Track.ReferenceY;
scenario.Track.RacingLineHeading=scenario.Track.ReferenceHeading;
scenario.Track.RacingLineCurvature=scenario.Track.ReferenceCurvature;
scenario.Track.RacingLineEnvelopeClearance=scenario.Track.ReferenceEnvelopeClearance;
scenario.Track.RacingLineBoundaryCorrectionSign=scenario.Track.ReferenceBoundaryCorrectionSign;
scenario.Track.RacingLineSampleDistance=scenario.Track.SampleDistance;
scenario.Track.RacingLineLength=sum(hypot(diff(scenario.Track.ReferenceX),diff(scenario.Track.ReferenceY)));
scenario.ReferenceSpeedSource='nonlinear minimum-time mission optimization';
end
