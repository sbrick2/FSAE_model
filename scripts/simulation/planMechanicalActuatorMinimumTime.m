function plan = planMechanicalActuatorMinimumTime(track,p,options)
%PLANMECHANICALMINIMUMTIME Sparse full-lap minimum-time multiple shooting.
% This solves for the path, states, actuator inputs and interval durations.
% The speed-planning line supplies an initial guess, never a speed constraint.
% A local NLP solution is accepted only after independent residual checks.
arguments
    track (1,1) struct
    p (1,1) struct
    options.NodeDistance (1,1) double {mustBePositive} = 4
    options.MaximumIterations (1,1) double {mustBeInteger,mustBePositive} = 200
    options.ConstraintTolerance (1,1) double {mustBePositive} = 1e-3
    options.InitialSpeed (1,1) double {mustBeNonnegative} = 0
    options.NumberOfLaps (1,1) double {mustBeInteger,mustBePositive} = 1
    options.StageFunction (1,1) function_handle = @mechanicalDriverActuatorStage
    options.BatchFunction = []
    options.ShootingThreads (1,1) double {mustBeInteger,mustBeNonnegative} = 6
    options.Display (1,1) string = "none"
    options.Algorithm (1,1) string {mustBeMember(options.Algorithm,["auto","interior-point","sqp","sparse-sqp","restore"])} = "auto"
    options.InitialPlan (1,1) struct = struct()
    options.ProgressFile (1,1) string = ""
    options.CancelFile (1,1) string = ""
    options.MaximumSolveSeconds (1,1) double {mustBePositive} = Inf
    options.MaximumRefinements (1,1) double {mustBeInteger,mustBeNonnegative} = 6
end
if ~isfield(p,'EnableRegen'),p.EnableRegen=true;end
station=mechanicalDriverShootingNodes(track,options.NodeDistance,options.NumberOfLaps);
count=numel(station);
source=(0:numel(track.X)-1)'*track.SampleDistance;
sampleStation=station;
if options.NumberOfLaps>1
    assert(track.IsClosed,'FSAE:MechanicalDriver:OpenTrackLaps','Multiple laps require a closed track.');
    sampleStation=mod(station,track.Length);
end
sourceCurvature=double(track.Curvature(:));
sourceHeading=unwrap(double(track.Heading(:)));
sourceLeft=double(track.LeftHalfWidth(:));
sourceRight=double(track.RightHalfWidth(:));
sourceSpeed=double(track.ReferenceSpeed(:));
if track.IsClosed && track.Length > source(end)
    turn=2*pi*round((sourceHeading(end)-sourceHeading(1)+atan2( ...
        sin(sourceHeading(1)-sourceHeading(end)),cos(sourceHeading(1)-sourceHeading(end))))/(2*pi));
    source=[source;track.Length];
    sourceCurvature=[sourceCurvature;sourceCurvature(1)];
    sourceHeading=[sourceHeading;sourceHeading(1)+turn];
    sourceLeft=[sourceLeft;sourceLeft(1)];
    sourceRight=[sourceRight;sourceRight(1)];
    sourceSpeed=[sourceSpeed;sourceSpeed(1)];
end
curvature=interp1(source,sourceCurvature,sampleStation,'linear','extrap');
heading=interp1(source,sourceHeading,sampleStation,'linear','extrap');
if options.NumberOfLaps>1
    lapTurn=sourceHeading(end)-sourceHeading(1);
    heading=heading+floor(station/track.Length)*lapTurn;
end
left=interp1(source,sourceLeft,sampleStation,'linear','extrap');
right=interp1(source,sourceRight,sampleStation,'linear','extrap');
speed=max(1,interp1(source,sourceSpeed,sampleStation,'linear','extrap'));
speed(1)=options.InitialSpeed;
maximumDriveAcceleration=4*p.MotorTorqueLimit*p.GearProduct/(p.TireRadius*p.Mass);
for j=2:count
    speed(j)=min(speed(j),sqrt(speed(j-1)^2+2*maximumDriveAcceleration*(station(j)-station(j-1))));
end
[initial,lower,upper]=initialGuess(station,curvature,speed,p);
if isfield(options.InitialPlan,'Station')
    seed=options.InitialPlan;
    assert(isequal(seed.Station,station),'FSAE:MechanicalDriver:WarmStartMesh', ...
        'The planning warm start must use the same shooting stations.');
    initial=[seed.State(:);seed.Control(:);seed.Interval(:)];
end
nv=numel(initial); intervals=count-1; nx=22;
nodes=[1:intervals;2:count];
localColumns=zeros(51,intervals);
for j=1:intervals
    localColumns(:,j)=[(j-1)*nx+(1:2*nx), ...
        nx*count+(j-1)*6+(1:6),nx*count+6*intervals+j].';
end
rowC=repmat(reshape(localColumns,51,1,intervals),1,28,1);
colC=repmat(reshape(1:28*intervals,1,28,intervals),51,1,1);
rowE=repmat(reshape(localColumns,51,1,intervals),1,nx,1);
colE=repmat(reshape(1:nx*intervals,1,nx,intervals),51,1,1);
integrationLimit=mechanicalDriverPlanningIntegrationStep( ...
    reshape(initial(1:nx*count),nx,count),p);
% Leave room for interval growth without repeatedly changing the fixed mesh.
integrationSteps=max(1,ceil(1.5*initial(nx*count+6*intervals+(1:intervals))./integrationLimit(:))+1);
if isfield(options.InitialPlan,'IntegrationSubsteps')
    previousSteps=options.InitialPlan.IntegrationSubsteps(:);
    integrationSteps=max(integrationSteps,previousSteps);
    % Preserve every valid warm-start grid, including an iteration-limited
    % checkpoint. Changing a valid grid changes its nonlinear defects and
    % discards the feasibility progress that continuation is meant to keep.
    durations=initial(nx*count+6*intervals+(1:intervals));
    valid=isfinite(previousSteps) & previousSteps>=1 & previousSteps==fix(previousSteps) & ...
        durations./previousSteps<=integrationLimit(:)*(1+1e-9);
    integrationSteps(valid)=previousSteps(valid);
end
% Initial pose, speed and motor state are physical start conditions. Time is
% a decision variable, so a standing start needs no spatial speed division.
fixed=[1:5,7:22];
start=zeros(nx,1); start(5)=options.InitialSpeed; start(17)=p.InitialSOC;
lower(fixed)=start(fixed); upper(fixed)=start(fixed);
stateIndices=reshape(1:nx*count,nx,count);
lower(stateIndices(6,:))=station; upper(stateIndices(6,:))=station;
initial=min(upper,max(lower,initial));
if ~isfield(options.InitialPlan,'Station')
    % Use the shared physical predictor to accumulate energy along the cold
    % seed. Flat SOC creates a battery defect in every powered interval.
    % Completed-lap warm starts already contain physical battery history.
    if ~isempty(options.BatchFunction)
        [~,energyDefects]=options.BatchFunction(initial(localColumns), ...
            curvature(nodes),heading(nodes),left(nodes),right(nodes),p, ...
            integrationSteps.',options.ShootingThreads,false);
    else
        energyDefects=zeros(nx,intervals);
        for j=1:intervals
            pair=nodes(:,j).';
            [~,energyDefects(:,j)]=options.StageFunction(initial(localColumns(:,j)), ...
                curvature(pair),heading(pair),left(pair),right(pair),p, ...
                integrationSteps(j),false);
        end
    end
    initial(stateIndices(17,:))=p.InitialSOC- ...
        [0,cumsum(energyDefects(17,:)*p.StateScale(17))];
    initial=min(upper,max(lower,initial));
end
% Keep the regeneration mode fixed within each constant-control interval.
% A negative motor target is allowed only after two consecutive shooting
% states are below the native SOC cutoff. This puts the discrete availability
% choice outside the smooth NLP and avoids differentiating a mid-step switch.
% The physical predictor still applies the native cutoff at every substep.
initialStates=reshape(initial(1:nx*count),nx,count);
regenerationStages=false(1,intervals);
for j=2:intervals
    regenerationStages(j)=p.EnableRegen && initialStates(17,j-1)<p.SOCUpperLimit && ...
        initialStates(17,j)<p.SOCUpperLimit;
end
controlIndices=reshape(nx*count+(1:6*intervals),6,intervals);
blocked=controlIndices(2:5,~regenerationStages);
lower(blocked)=max(0,lower(blocked));
eligibleNodes=unique([find(regenerationStages),find(regenerationStages)+1]);
% Keep finite-difference samples inside the selected charging mode. This is
% a numerical phase margin, not a change to the native battery cutoff.
phaseMargin=10e-6*max(p.StateScale(17),p.SOCUpperLimit);
upper(stateIndices(17,eligibleNodes))=min(upper(stateIndices(17,eligibleNodes)), ...
    p.SOCUpperLimit-phaseMargin);
initial=min(upper,max(lower,initial));
variableScale=[repmat(p.StateScale,count,1); ...
    repmat(p.ControlScale,intervals,1);0.3*ones(intervals,1)];
initial=initial./variableScale;
lower=lower./variableScale; upper=upper./variableScale;
% Station and the physical start are fixed data, not solver coordinates.
% The native powertrain directly applies each rate-limited command, so the
% two torque-state copies are identical at every shooting endpoint. Remove
% their repeated variables/equalities while preserving the 22-state public
% trajectory and independently checking all 22 defects after the solve.
aliases=reshape((0:count-1)*nx+(19:22).',[],1);
sources=aliases-6;
aliasScale=variableScale(sources)./variableScale(aliases);
initial(aliases)=initial(sources).*aliasScale;
independent=setdiff(find(lower<upper),aliases);
coordinate=zeros(nv,1);coordinate(independent)=1:numel(independent);
coordinate(aliases)=coordinate(sources);
included=find(coordinate>0);
coefficient=ones(nv,1);coefficient(aliases)=aliasScale;
embedding=sparse(included,coordinate(included),coefficient(included),nv,numel(independent));
fixedBase=initial;fixedBase(included)=0;
equalityRows=reshape((0:intervals-1)*nx+(1:18).',[],1);
algorithm=options.Algorithm;
if algorithm=="auto"
    algorithm="interior-point";
    if nv<2000,algorithm="sqp";end
end
fminconAlgorithm=algorithm;
if algorithm=="sparse-sqp" || algorithm=="restore",fminconAlgorithm="interior-point";end
opts=optimoptions('fmincon','Algorithm',char(fminconAlgorithm), ...
    'SpecifyObjectiveGradient',true,'SpecifyConstraintGradient',true, ...
    'Display',char(options.Display), ...
    'MaxIterations',options.MaximumIterations, ...
    'ConstraintTolerance',options.ConstraintTolerance, ...
    'OptimalityTolerance',1e-2,'MaxFunctionEvaluations',100000, ...
    'MaxTime',options.MaximumSolveSeconds);
if algorithm=="interior-point"
    opts.HessianApproximation='lbfgs';
    % Tire saturation and contact changes can trap ordinary time-reducing
    % steps at an infeasible trajectory. Prioritize physical feasibility
    % before the separate sparse SQP certifies minimum-time optimality.
    opts.EnableFeasibilityMode=true;
    opts.SubproblemAlgorithm='cg';
    opts.MaxProjCGIter=50;
    opts.InitBarrierParam=1e-4;
end
progressTimer=tic; lastProgress=-Inf;
constraintSeconds=0;constraintEvaluations=0;derivativeEvaluations=0;
solverPhase=algorithm;certificateRequested=false;
restorationStart=[];restorationViolation=Inf;
meshRefinementRequested=false;
if strlength(options.ProgressFile)>0 || strlength(options.CancelFile)>0 || ...
        isfinite(options.MaximumSolveSeconds) || (algorithm=="interior-point" && options.Algorithm=="auto")
    opts.OutputFcn=@writeProgress;
end
if algorithm=="restore"
    restorationOptions=createRestorationOptions();
    [coordinates,~,~,exitflag,output]=lsqnonlin(@restorationResidual, ...
        initial(independent),lower(independent),upper(independent),restorationOptions);
    time=reducedObjective(coordinates);
    % Feasibility least squares is not a minimum-time optimality certificate.
    output.firstorderopt=Inf;
elseif algorithm=="sparse-sqp"
    [coordinates,time,exitflag,output]=solveMechanicalSparseSQP(@reducedObjective,@reducedConstraints, ...
        initial(independent),lower(independent),upper(independent), ...
        MaximumIterations=options.MaximumIterations,MaximumSolveSeconds=options.MaximumSolveSeconds, ...
        ConstraintTolerance=options.ConstraintTolerance,OptimalityTolerance=0.05,OutputFcn=@writeProgress);
elseif algorithm=="interior-point" && options.Algorithm=="auto" && ...
        isfield(options.InitialPlan,'ExitFlag') && options.InitialPlan.ExitFlag==0
    % Restore any defects left by the last time-reducing step before
    % restarting the time optimizer. A merit line search can otherwise keep
    % making tiny time improvements just outside the feasibility threshold.
    coordinates=initial(independent);
    restorationOutput=struct('iterations',0,'firstorderopt',Inf);
    [warmC,warmE]=reducedConstraints(coordinates);
    warmViolation=max([0;warmC;abs(warmE)]);
    if warmViolation>options.ConstraintTolerance
        solverPhase="restoration";
        [coordinates,~,~,restorationFlag,restorationOutput]=lsqnonlin( ...
            @restorationResidual,coordinates,lower(independent),upper(independent), ...
            createRestorationOptions());
    end
    remainingSeconds=options.MaximumSolveSeconds-toc(progressTimer);
    cancelled=strlength(options.CancelFile)>0 && isfile(options.CancelFile);
    if remainingSeconds>0 && ~cancelled && ~meshRefinementRequested
        solverPhase="sparse-sqp";
        [coordinates,time,exitflag,output]=solveMechanicalSparseSQP(@reducedObjective,@reducedConstraints, ...
            coordinates,lower(independent),upper(independent), ...
            MaximumIterations=options.MaximumIterations,MaximumSolveSeconds=remainingSeconds, ...
            ConstraintTolerance=options.ConstraintTolerance,OptimalityTolerance=0.05,OutputFcn=@writeProgress);
        if warmViolation>options.ConstraintTolerance
            output.Restoration=restorationOutput;output.RestorationExitFlag=restorationFlag;
        end
    else
        time=reducedObjective(coordinates);exitflag=-1;
        output=restorationOutput;output.firstorderopt=Inf;
    end
elseif algorithm=="interior-point" && options.Algorithm=="auto"
    % The interior-point barrier is useful for restoring a physically valid
    % trajectory. Its multiplier estimate need not certify that trajectory.
    % Check the actual nonlinear KKT conditions with an independent sparse
    % QP, and keep optimizing time if the certificate does not pass.
    certified=false;
    if isfield(options.InitialPlan,'Station')
        solverPhase="sparse-sqp";
        [coordinates,time,exitflag,output]=solveMechanicalSparseSQP(@reducedObjective,@reducedConstraints, ...
            initial(independent),lower(independent),upper(independent),MaximumIterations=0, ...
            MaximumSolveSeconds=options.MaximumSolveSeconds, ...
            ConstraintTolerance=options.ConstraintTolerance,OptimalityTolerance=0.05,OutputFcn=@writeProgress);
        certified=exitflag>0 && output.constrviolation<=options.ConstraintTolerance && output.firstorderopt<=0.05;
    end
    if ~certified
        solverPhase="interior-point";
        [coordinates,time,exitflag,output]=fmincon(@reducedObjective,initial(independent),[],[],[],[], ...
            lower(independent),upper(independent),@reducedConstraints,opts);
        if certificateRequested
            interiorOutput=output;solverPhase="sparse-sqp";
            [coordinates,time,exitflag,output]=solveMechanicalSparseSQP(@reducedObjective,@reducedConstraints, ...
                coordinates,lower(independent),upper(independent), ...
                MaximumIterations=max(1,options.MaximumIterations-interiorOutput.iterations), ...
                MaximumSolveSeconds=options.MaximumSolveSeconds-toc(progressTimer), ...
                ConstraintTolerance=options.ConstraintTolerance,OptimalityTolerance=0.05,OutputFcn=@writeProgress);
            output.InteriorPoint=interiorOutput;
            output.algorithm='interior-point feasibility and independently certified sparse SQP';
        elseif exitflag~=-1 && options.MaximumSolveSeconds-toc(progressTimer)>0
            [failedC,failedE]=reducedConstraints(coordinates);
            failedViolation=max([0;failedC;abs(failedE); ...
                lower(independent)-coordinates;coordinates-upper(independent)]);
            if failedViolation>options.ConstraintTolerance
                % A small interior-point step at an infeasible trajectory is
                % not a terminal plan. Restore the actual shooting defects
                % before asking the time optimizer for a KKT certificate.
                interiorOutput=output;solverPhase="restoration";
                if restorationViolation<failedViolation
                    coordinates=restorationStart;
                end
                restorationOptions=createRestorationOptions();
                [coordinates,~,~,restorationFlag,restorationOutput]=lsqnonlin( ...
                    @restorationResidual,coordinates,lower(independent), ...
                    upper(independent),restorationOptions);
                remainingSeconds=options.MaximumSolveSeconds-toc(progressTimer);
                cancelled=strlength(options.CancelFile)>0 && isfile(options.CancelFile);
                if remainingSeconds>0 && ~cancelled && ~meshRefinementRequested
                    solverPhase="sparse-sqp";
                    [coordinates,time,exitflag,output]=solveMechanicalSparseSQP( ...
                        @reducedObjective,@reducedConstraints,coordinates, ...
                        lower(independent),upper(independent), ...
                        MaximumIterations=options.MaximumIterations, ...
                        MaximumSolveSeconds=remainingSeconds, ...
                        ConstraintTolerance=options.ConstraintTolerance, ...
                        OptimalityTolerance=0.05,OutputFcn=@writeProgress);
                else
                    time=reducedObjective(coordinates);exitflag=-1;
                    output=restorationOutput;output.firstorderopt=Inf;
                end
                output.InteriorPoint=interiorOutput;
                output.Restoration=restorationOutput;
                output.RestorationExitFlag=restorationFlag;
                output.algorithm='interior-point, feasibility restoration and independently certified sparse SQP';
            end
        end
    end
else
    [coordinates,time,exitflag,output]=fmincon(@reducedObjective,initial(independent),[],[],[],[], ...
        lower(independent),upper(independent),@reducedConstraints,opts);
    if options.Algorithm=="auto" && options.MaximumSolveSeconds-toc(progressTimer)>0 && ...
            ~(strlength(options.CancelFile)>0 && isfile(options.CancelFile))
        [sqpC,sqpE]=reducedConstraints(coordinates);
        sqpVec=[0;sqpC;abs(sqpE);lower(independent)-coordinates;coordinates-upper(independent)];
        if any(~isfinite(sqpVec)),sqpViolation=inf;else,sqpViolation=max(sqpVec);end
        if exitflag<=0 || sqpViolation>options.ConstraintTolerance || output.firstorderopt>0.05
            sqpOutput=output;
            restorationOutput=struct('iterations',0,'firstorderopt',Inf);
            restorationFlag=0;
            if sqpViolation>options.ConstraintTolerance
                solverPhase="restoration";
                restorationOptions=createRestorationOptions();
                [coordinates,~,~,restorationFlag,restorationOutput]=lsqnonlin( ...
                    @restorationResidual,coordinates,lower(independent), ...
                    upper(independent),restorationOptions);
            end
            remainingSeconds=options.MaximumSolveSeconds-toc(progressTimer);
            cancelled=strlength(options.CancelFile)>0 && isfile(options.CancelFile);
            if remainingSeconds>0 && ~cancelled
                solverPhase="sparse-sqp";
                [coordinates,time,exitflag,output]=solveMechanicalSparseSQP( ...
                    @reducedObjective,@reducedConstraints,coordinates, ...
                    lower(independent),upper(independent), ...
                    MaximumIterations=options.MaximumIterations, ...
                    MaximumSolveSeconds=remainingSeconds, ...
                    ConstraintTolerance=options.ConstraintTolerance, ...
                    OptimalityTolerance=0.05,OutputFcn=@writeProgress);
                output.InitialSQP=sqpOutput;
                if sqpViolation>options.ConstraintTolerance
                    output.Restoration=restorationOutput;
                    output.RestorationExitFlag=restorationFlag;
                end
            end
        end
    end
end
solution=expandCoordinates(coordinates);
[c,eq]=constraints(solution);
violation=max([0;c;abs(eq);lower-solution;solution-upper]);
if any(~isfinite(c)) || any(~isfinite(eq)),violation=Inf;end
solution=solution.*variableScale;
plan=struct('Station',station,'State',reshape(solution(1:nx*count),nx,count), ...
    'Control',reshape(solution(nx*count+(1:6*intervals)),6,intervals), ...
    'Interval',solution(nx*count+6*intervals+(1:intervals)).', ...
    'IntegrationSubsteps',integrationSteps.', ...
    'Time',sum(solution(nx*count+6*intervals+(1:intervals))), ...
    'ObjectiveValue',time,'ExitFlag',exitflag,'SolverOutput',output, ...
    'ConstraintViolation',violation, ...
    'FirstOrderOptimality',output.firstorderopt, ...
    'Feasible',isfinite(time) && violation<=options.ConstraintTolerance, ...
    'Accepted',exitflag>0 && isfinite(time) && violation<=options.ConstraintTolerance && ...
        output.firstorderopt<=0.05, ...
    'InitialSpeed',options.InitialSpeed);
assert(all(isfinite(solution)),'FSAE:MechanicalDriver:NonfinitePlan', ...
    'Minimum-time optimization returned nonfinite values.');
plan.IntegrationStepLimit=mechanicalDriverPlanningIntegrationStep(plan.State,p);
plan.IntegrationMeshValid=all(plan.Interval./plan.IntegrationSubsteps<=plan.IntegrationStepLimit*(1+1e-9));
plan.RegenerationStages=regenerationStages;
updatedStages=false(1,intervals);
for j=2:intervals
    updatedStages(j)=p.EnableRegen && plan.State(17,j-1)<p.SOCUpperLimit && plan.State(17,j)<p.SOCUpperLimit;
end
availabilityChanged=~isequal(updatedStages,regenerationStages);
plan.Accepted=plan.Accepted && plan.IntegrationMeshValid;
attempt=struct('ExitFlag',exitflag,'Iterations',output.iterations, ...
    'ConstraintViolation',violation,'FirstOrderOptimality',output.firstorderopt, ...
    'Time',plan.Time,'IntegrationMeshValid',plan.IntegrationMeshValid);
plan.NumericalAttempts=attempt;
remainingSeconds=options.MaximumSolveSeconds-toc(progressTimer);
cancelled=strlength(options.CancelFile)>0 && isfile(options.CancelFile);
if options.MaximumRefinements>0 && (exitflag~=-1 || meshRefinementRequested) && ...
        remainingSeconds>0 && ~cancelled && ...
        (~plan.IntegrationMeshValid || availabilityChanged || ...
            (~plan.Accepted && (plan.Feasible || exitflag==0)))
    refined=planMechanicalActuatorMinimumTime(track,p,NodeDistance=options.NodeDistance, ...
        MaximumIterations=options.MaximumIterations, ...
        ConstraintTolerance=options.ConstraintTolerance,InitialSpeed=options.InitialSpeed, ...
        NumberOfLaps=options.NumberOfLaps,StageFunction=options.StageFunction, ...
        Display=options.Display,Algorithm=options.Algorithm,InitialPlan=plan, ...
        BatchFunction=options.BatchFunction,ShootingThreads=options.ShootingThreads, ...
        ProgressFile=options.ProgressFile,CancelFile=options.CancelFile, ...
        MaximumSolveSeconds=remainingSeconds,MaximumRefinements=options.MaximumRefinements-1);
    refined.NumericalAttempts=[attempt,refined.NumericalAttempts];
    plan=refined;
end

    function stop=writeProgress(iterate,values,state)
        elapsed=toc(progressTimer);
        if solverPhase=="interior-point" && values.constrviolation<restorationViolation
            restorationStart=iterate;restorationViolation=values.constrviolation;
        end
        stop=elapsed>=options.MaximumSolveSeconds || ...
            (strlength(options.CancelFile)>0 && isfile(options.CancelFile));
        if ~stop && options.Algorithm=="auto" && options.MaximumRefinements>0 && state~="done"
            physical=expandCoordinates(iterate).*variableScale;
            states=reshape(physical(1:nx*count),nx,count);
            durations=physical(nx*count+6*intervals+(1:intervals));
            limits=mechanicalDriverPlanningIntegrationStep(states,p);
            if any(durations./integrationSteps>limits(:)*(1+1e-9))
                % Slower states can make a previously adequate grid stiff.
                % Restart on a finer fixed grid before optimizing that flow.
                meshRefinementRequested=true;stop=true;
            end
        end
        if ~stop && solverPhase=="interior-point" && options.Algorithm=="auto" && ...
                state~="done" && values.constrviolation<=options.ConstraintTolerance
            certificateRequested=true;stop=true;
        end
        if strlength(options.ProgressFile)==0,return;end
        if state=="iter" && elapsed-lastProgress<5 && ~stop,return;end
        entry=struct('ElapsedSeconds',elapsed,'State',state, ...
            'RefinementsRemaining',options.MaximumRefinements, ...
            'SolverPhase',solverPhase,'Iteration',values.iteration,'Objective',values.fval, ...
            'ConstraintViolation',values.constrviolation, ...
            'FirstOrderOptimality',values.firstorderopt, ...
            'ConstraintSeconds',constraintSeconds,'ConstraintEvaluations',constraintEvaluations, ...
            'DerivativeEvaluations',derivativeEvaluations,'StopRequested',stop);
        entry.MeshRefinementRequested=meshRefinementRequested;
        file=fopen(options.ProgressFile,'a');
        if file>=0
            fprintf(file,'%s\n',jsonencode(entry));fclose(file);
        end
        lastProgress=elapsed;
        physical=expandCoordinates(iterate).*variableScale;
        partial=struct('Station',station,'State',reshape(physical(1:nx*count),nx,count), ...
            'Control',reshape(physical(nx*count+(1:6*intervals)),6,intervals), ...
            'Interval',physical(nx*count+6*intervals+(1:intervals)).', ...
            'IntegrationSubsteps',integrationSteps.','Accepted',false, ...
            'ConstraintViolation',values.constrviolation, ...
            'FirstOrderOptimality',values.firstorderopt);
        checkpoint=char(options.ProgressFile+".checkpoint.mat");
        temporary=[checkpoint,'.tmp.mat'];save(temporary,'partial');
        movefile(temporary,checkpoint,'f');
    end

    function full=expandCoordinates(coordinates)
        full=fixedBase+embedding*coordinates;
    end

    function [cost,g]=reducedObjective(coordinates)
        [cost,fullGradient]=objective(expandCoordinates(coordinates));
        g=embedding.'*fullGradient;
    end

    function [c,eq,jc,je]=reducedConstraints(coordinates)
        if strlength(options.CancelFile)>0 && isfile(options.CancelFile)
            error('FSAE:MechanicalDriver:PlanningCancelled', ...
                'Minimum-time planning cancelled; the latest unaccepted checkpoint is preserved.');
        end
        if nargout>2
            [c,fullEquality,fullC,fullE]=constraints(expandCoordinates(coordinates));
            jc=embedding.'*fullC;
            je=embedding.'*fullE(:,equalityRows);
        else
            [c,fullEquality]=constraints(expandCoordinates(coordinates));
        end
        eq=fullEquality(equalityRows);
    end

    function [residual,jacobian]=restorationResidual(coordinates)
        if nargout>1
            [c,eq,jc,je]=reducedConstraints(coordinates);
            jacobian=[je.';spdiags(double(c>0),0,numel(c),numel(c))*jc.'];
        else
            [c,eq]=reducedConstraints(coordinates);
        end
        residual=[eq;max(c,0)];
    end

    function stop=writeRestorationProgress(iterate,values,state)
        [c,eq]=reducedConstraints(iterate);
        violation=max([0;c;abs(eq);lower(independent)-iterate;iterate-upper(independent)]);
        progress=struct('iteration',values.iteration, ...
            'fval',reducedObjective(iterate),'constrviolation',violation, ...
            'firstorderopt',Inf);
        stop=writeProgress(iterate,progress,state);
        % Stop restoration as soon as physical feasibility is recovered.
        % Only the subsequent minimum-time solve may accept the trajectory.
        stop=stop || (state~="done" && violation<=options.ConstraintTolerance);
    end

    function restorationOptions=createRestorationOptions()
        restorationOptions=optimoptions('lsqnonlin','Algorithm','trust-region-reflective', ...
            'SpecifyObjectiveGradient',true,'Display',char(options.Display), ...
            'MaxIterations',options.MaximumIterations,'FunctionTolerance',1e-10, ...
            'StepTolerance',1e-10,'OptimalityTolerance',1e-8, ...
            'OutputFcn',@writeRestorationProgress);
    end

    function [cost,g]=objective(z)
        z=z.*variableScale;
        g=zeros(nv,1);
        timeColumns=nx*count+6*intervals+(1:intervals);
        cost=sum(z(timeColumns)); g(timeColumns)=1;
        % Tiny control variation penalty selects smooth solutions among
        % almost-equal lap times. It does not substitute curvature for time.
        controls=reshape(z(nx*count+(1:6*intervals)),6,intervals)./p.ControlScale;
        change=diff(controls,1,2);
        cost=cost+1e-4*sum(change.^2,'all');
        controlGradient=zeros(6,intervals);
        controlGradient(:,1:end-1)=controlGradient(:,1:end-1)-2e-4*change;
        controlGradient(:,2:end)=controlGradient(:,2:end)+2e-4*change;
        g(nx*count+(1:6*intervals))=reshape(controlGradient./p.ControlScale,[],1);
        g=g.*variableScale;
    end

    function [c,eq,jc,je]=constraints(z)
        constraintTimer=tic;
        z=z.*variableScale;
        derivatives=nargout>2;
        if ~isempty(options.BatchFunction)
            [blockC,blockE,localC,localE]=options.BatchFunction( ...
                z(localColumns),curvature(nodes),heading(nodes),left(nodes),right(nodes), ...
                p,integrationSteps.',options.ShootingThreads,derivatives);
        else
            blockC=zeros(28,intervals);blockE=zeros(nx,intervals);
            localC=zeros(28,51,intervals);localE=zeros(nx,51,intervals);
            for interval=1:intervals
                pair=nodes(:,interval).';
                [blockC(:,interval),blockE(:,interval),localC(:,:,interval),localE(:,:,interval)]= ...
                    options.StageFunction(z(localColumns(:,interval)),curvature(pair), ...
                    heading(pair),left(pair),right(pair),p,integrationSteps(interval),derivatives);
            end
        end
        c=blockC(:);eq=blockE(:);jc=[];je=[];
        if derivatives
            valuesC=permute(localC,[2,1,3]);valuesE=permute(localE,[2,1,3]);
            jc=sparse(rowC(:),colC(:),valuesC(:).*variableScale(rowC(:)),nv,numel(c));
            je=sparse(rowE(:),colE(:),valuesE(:).*variableScale(rowE(:)),nv,numel(eq));
            derivativeEvaluations=derivativeEvaluations+1;
        end
        constraintSeconds=constraintSeconds+toc(constraintTimer);
        constraintEvaluations=constraintEvaluations+1;
    end
end

function [z,lb,ub]=initialGuess(s,k,v,p)
n=numel(s); m=n-1;
x=zeros(22,n); x(5,:)=v; x(6,:)=s; x(4,:)=v.*k;
x(3,:)=v.*(p.RearDistance-p.Mass*p.FrontDistance*v.^2/ ...
    (p.Wheelbase*p.RearStiffness)).*k;
x(2,:)=-atan2(x(3,:),v);
x(17,:)=p.InitialSOC;
x(18,:)=atan(p.Wheelbase*k)+p.Mass*v.^2.*k/p.Wheelbase* ...
    (p.RearDistance/p.FrontStiffness-p.FrontDistance/p.RearStiffness);
x(18,:)=min(p.MaximumSteeringAngle,max(-p.MaximumSteeringAngle,x(18,:)));
u=zeros(6,m);u(1,:)=x(18,1:m);
acceleration=diff(v.^2)./(2*diff(s));
force=p.Mass*acceleration+0.5*p.AirDensity*p.DragArea*v(1:m).^2;
u(2:5,:)=repmat(max(0,force)*p.TireRadius/(4*p.GearProduct),4,1);
u(2:5,:)=min(p.MotorTorqueLimit,u(2:5,:));
u(6,:)=min(1,max(0,-force)*p.TireRadius/max(sum(p.BrakeMaxTorque),1e-9));
x(13:16,1:m)=u(2:5,:);
x(19:22,:)=x(13:16,:);
for j=1:n
    downforce=0.5*p.AirDensity*v(j)^2*p.DownforceArea;
    ax=0; if j<n, ax=acceleration(j); end
    external=[-downforce;p.Mass*v(j)^2*k(j)*p.CGHeight; ...
        p.FrontDistance*downforce*p.DownforceFront- ...
        p.RearDistance*downforce*(1-p.DownforceFront)-p.Mass*ax*p.CGHeight- ...
        p.CornerX.'*p.SuspensionMechanics(18:21)];
    x(7:9,j)=p.BodyStiffness\external;
end
dt=2*diff(s)./max(v(1:m)+v(2:n),0.6);
z=[x(:);u(:);dt(:)];
stateLower=[-5;-0.8;-25;-15;0;0;-0.15;-0.4;-0.4;-5;-10;-10; ...
    -p.MotorTorqueLimit*ones(4,1);0;-p.MaximumSteeringAngle; ...
    -p.MotorTorqueLimit*ones(4,1)];
stateUpper=-stateLower;
stateUpper(5)=p.MotorSpeedLimit*p.TireRadius/p.GearRatio;
stateUpper(6)=s(end); stateUpper(17)=1;
controlLower=[-p.MaximumSteeringAngle;-p.MotorTorqueLimit*ones(4,1);0];
controlUpper=[p.MaximumSteeringAngle;p.MotorTorqueLimit*ones(4,1);1];
lb=[repmat(stateLower,n,1);repmat(controlLower,m,1);0.001*ones(m,1)];
ub=[repmat(stateUpper,n,1);repmat(controlUpper,m,1);10*ones(m,1)];
z=min(ub,max(lb,z));
end




