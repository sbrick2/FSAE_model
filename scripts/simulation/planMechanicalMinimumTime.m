function plan = planMechanicalMinimumTime(track,p,options)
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
    options.StageFunction (1,1) function_handle = @mechanicalDriverCollocationStage
    options.BatchFunction = []
    options.ShootingThreads (1,1) double {mustBeInteger,mustBeNonnegative} = 6
    options.Display (1,1) string = "none"
    options.Algorithm (1,1) string {mustBeMember(options.Algorithm,["auto","interior-point","sqp","sparse-sqp"])} = "auto"
    options.InitialPlan (1,1) struct = struct()
    options.ProgressFile (1,1) string = ""
    options.CancelFile (1,1) string = ""
    options.MaximumSolveSeconds (1,1) double {mustBePositive} = Inf
    options.MaximumRefinements (1,1) double {mustBeInteger,mustBeNonnegative} = 2
end
station=mechanicalDriverShootingNodes(track,options.NodeDistance,options.NumberOfLaps);
count=numel(station);
source=(0:numel(track.X)-1)*track.SampleDistance;
sampleStation=station;
if options.NumberOfLaps>1
    assert(track.IsClosed,'FSAE:MechanicalDriver:OpenTrackLaps','Multiple laps require a closed track.');
    sampleStation=mod(station,track.Length);
end
curvature=interp1(source,track.Curvature,sampleStation,'linear','extrap');
heading=interp1(source,unwrap(track.Heading),sampleStation,'linear','extrap');
if options.NumberOfLaps>1
    sourceHeading=unwrap(track.Heading);
    turn=2*pi*round((sourceHeading(end)-sourceHeading(1))/(2*pi));
    heading=heading+floor(station/track.Length)*turn;
end
left=interp1(source,track.LeftHalfWidth,sampleStation,'linear','extrap');
right=interp1(source,track.RightHalfWidth,sampleStation,'linear','extrap');
speed=max(1,interp1(source,track.ReferenceSpeed,sampleStation,'linear','extrap'));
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
localColumns=zeros(48,intervals);
for j=1:intervals
    localColumns(:,j)=[(j-1)*nx+(1:2*nx), ...
        nx*count+(j-1)*3+(1:3),nx*count+3*intervals+j].';
end
rowC=repmat(reshape(localColumns,48,1,intervals),1,28,1);
colC=repmat(reshape(1:28*intervals,1,28,intervals),48,1,1);
rowE=repmat(reshape(localColumns,48,1,intervals),1,nx,1);
colE=repmat(reshape(1:nx*intervals,1,nx,intervals),48,1,1);
integrationSteps=max(1,ceil(initial(nx*count+3*intervals+(1:intervals))/p.IntegrationStep)+1);
if isfield(options.InitialPlan,'IntegrationSubsteps')
    integrationSteps=max(integrationSteps,options.InitialPlan.IntegrationSubsteps(:));
end
% Initial pose, speed and motor state are physical start conditions. Time is
% a decision variable, so a standing start needs no spatial speed division.
fixed=[1:5,7:22];
start=zeros(nx,1); start(5)=options.InitialSpeed; start(17)=p.InitialSOC;
lower(fixed)=start(fixed); upper(fixed)=start(fixed);
stateIndices=reshape(1:nx*count,nx,count);
lower(stateIndices(6,:))=station; upper(stateIndices(6,:))=station;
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
    algorithm="sparse-sqp";
    if nv<2000,algorithm="sqp";end
end
fminconAlgorithm=algorithm;
if algorithm=="sparse-sqp",fminconAlgorithm="interior-point";end
opts=optimoptions('fmincon','Algorithm',char(fminconAlgorithm), ...
    'SpecifyObjectiveGradient',true,'SpecifyConstraintGradient',true, ...
    'Display',char(options.Display), ...
    'MaxIterations',options.MaximumIterations, ...
    'ConstraintTolerance',options.ConstraintTolerance, ...
    'OptimalityTolerance',1e-2,'MaxFunctionEvaluations',100000, ...
    'MaxTime',options.MaximumSolveSeconds);
if algorithm=="interior-point"
    opts.HessianApproximation='lbfgs';
end
progressTimer=tic; lastProgress=-Inf;
constraintSeconds=0;constraintEvaluations=0;derivativeEvaluations=0;
if strlength(options.ProgressFile)>0 || strlength(options.CancelFile)>0 || ...
        isfinite(options.MaximumSolveSeconds)
    opts.OutputFcn=@writeProgress;
end
if algorithm=="sparse-sqp"
    [coordinates,time,exitflag,output]=solveMechanicalSparseSQP(@reducedObjective,@reducedConstraints, ...
        initial(independent),lower(independent),upper(independent), ...
        MaximumIterations=options.MaximumIterations,MaximumSolveSeconds=options.MaximumSolveSeconds, ...
        ConstraintTolerance=options.ConstraintTolerance,OutputFcn=@writeProgress);
else
    [coordinates,time,exitflag,output]=fmincon(@reducedObjective,initial(independent),[],[],[],[], ...
        lower(independent),upper(independent),@reducedConstraints,opts);
end
solution=expandCoordinates(coordinates);
[c,eq]=constraints(solution);
violation=max([0;c;abs(eq);lower-solution;solution-upper]);
if any(~isfinite(c)) || any(~isfinite(eq)),violation=Inf;end
solution=solution.*variableScale;
plan=struct('Station',station,'State',reshape(solution(1:nx*count),nx,count), ...
    'Control',reshape(solution(nx*count+(1:3*intervals)),3,intervals), ...
    'Interval',solution(nx*count+3*intervals+(1:intervals)).', ...
    'IntegrationSubsteps',integrationSteps.', ...
    'Time',sum(solution(nx*count+3*intervals+(1:intervals))), ...
    'ObjectiveValue',time,'ExitFlag',exitflag,'SolverOutput',output, ...
    'ConstraintViolation',violation, ...
    'FirstOrderOptimality',output.firstorderopt, ...
    'Feasible',isfinite(time) && violation<=options.ConstraintTolerance, ...
    'Accepted',exitflag>0 && isfinite(time) && violation<=options.ConstraintTolerance && ...
        output.firstorderopt<=0.05, ...
    'InitialSpeed',options.InitialSpeed);
assert(all(isfinite(solution)),'FSAE:MechanicalDriver:NonfinitePlan', ...
    'Minimum-time optimization returned nonfinite values.');
plan.IntegrationMeshValid=all(plan.Interval./plan.IntegrationSubsteps<=p.IntegrationStep*(1+1e-9));
plan.Accepted=plan.Accepted && plan.IntegrationMeshValid;
attempt=struct('ExitFlag',exitflag,'Iterations',output.iterations, ...
    'ConstraintViolation',violation,'FirstOrderOptimality',output.firstorderopt, ...
    'Time',plan.Time,'IntegrationMeshValid',plan.IntegrationMeshValid);
plan.NumericalAttempts=attempt;
remainingSeconds=options.MaximumSolveSeconds-toc(progressTimer);
if options.MaximumRefinements>0 && exitflag~=-1 && remainingSeconds>0 && ...
        (~plan.IntegrationMeshValid || (~plan.Accepted && plan.Feasible))
    refined=planMechanicalMinimumTime(track,p,NodeDistance=options.NodeDistance, ...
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
        stop=elapsed>=options.MaximumSolveSeconds || ...
            (strlength(options.CancelFile)>0 && isfile(options.CancelFile));
        if strlength(options.ProgressFile)==0,return;end
        if state=="iter" && elapsed-lastProgress<5 && ~stop,return;end
        entry=struct('ElapsedSeconds',elapsed,'State',state, ...
            'RefinementsRemaining',options.MaximumRefinements, ...
            'Iteration',values.iteration,'Objective',values.fval, ...
            'ConstraintViolation',values.constrviolation, ...
            'FirstOrderOptimality',values.firstorderopt, ...
            'ConstraintSeconds',constraintSeconds,'ConstraintEvaluations',constraintEvaluations, ...
            'DerivativeEvaluations',derivativeEvaluations,'StopRequested',stop);
        file=fopen(options.ProgressFile,'a');
        if file>=0
            fprintf(file,'%s\n',jsonencode(entry));fclose(file);
        end
        lastProgress=elapsed;
        physical=expandCoordinates(iterate).*variableScale;
        partial=struct('Station',station,'State',reshape(physical(1:nx*count),nx,count), ...
            'Control',reshape(physical(nx*count+(1:3*intervals)),3,intervals), ...
            'Interval',physical(nx*count+3*intervals+(1:intervals)).', ...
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

    function [cost,g]=objective(z)
        z=z.*variableScale;
        g=zeros(nv,1);
        timeColumns=nx*count+3*intervals+(1:intervals);
        cost=sum(z(timeColumns)); g(timeColumns)=1;
        % Tiny control variation penalty selects smooth solutions among
        % almost-equal lap times. It does not substitute curvature for time.
        controls=reshape(z(nx*count+(1:3*intervals)),3,intervals)./p.ControlScale;
        change=diff(controls,1,2);
        cost=cost+1e-4*sum(change.^2,'all');
        controlGradient=zeros(3,intervals);
        controlGradient(:,1:end-1)=controlGradient(:,1:end-1)-2e-4*change;
        controlGradient(:,2:end)=controlGradient(:,2:end)+2e-4*change;
        g(nx*count+(1:3*intervals))=reshape(controlGradient./p.ControlScale,[],1);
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
            localC=zeros(28,48,intervals);localE=zeros(nx,48,intervals);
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
u=zeros(3,m); u(1,:)=x(18,1:m);
acceleration=diff(v.^2)./(2*diff(s));
u(2,:)=p.Mass*acceleration+0.5*p.AirDensity*p.DragArea*v(1:m).^2;
u(2,:)=min(3*p.Mass*p.Gravity,max(-3*p.Mass*p.Gravity,u(2,:)));
x(13:16,1:m)=repmat(u(2,:)*p.TireRadius/(4*p.GearProduct),4,1);
x(13:16,:)=min(p.MotorTorqueLimit,max(0,x(13:16,:)));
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
controlBound=[p.MaximumSteeringAngle;3*p.Mass*p.Gravity; ...
    2*p.Mass*p.Gravity*p.Wheelbase];
lb=[repmat(stateLower,n,1);repmat(-controlBound,m,1);0.001*ones(m,1)];
ub=[repmat(stateUpper,n,1);repmat(controlBound,m,1);10*ones(m,1)];
z=min(ub,max(lb,z));
end
