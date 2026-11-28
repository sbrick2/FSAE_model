function [command,controls,info] = mechanicalDriverActuatorNMPC(initial,warm,t,p)
%MECHANICALDRIVERNMPC Joint path, speed and force optimization on two tracks.
% Fixed 16 stages, 96 controls, bounded SQP work and a convex QP subproblem.
% The optimized mechanical speed profile bounds every prediction node.
% Every accepted sequence is rolled out again
% through the nonlinear tire/suspension/actuator model after the final edit.
%#codegen
N=16; nv=96; nc=14*N;
scale=p.ControlScale;
normalized=warm./scale;
if all(abs(warm(:))<1e-12)
    distance=0;
    for j=1:N
        target=mechanicalDriverActuatorSampleTrajectory(t,distance);
        normalized(:,j)=target.Control./scale;
        distance=distance+max(1,target.Speed)*p.HorizonStep;
    end
end
absoluteLower=repmat([-p.MaximumSteeringAngle;-p.MotorTorqueLimit*ones(4,1);0]./scale,1,N);
absoluteUpper=repmat([p.MaximumSteeringAngle;p.MotorTorqueLimit*ones(4,1);1]./scale,1,N);
if isfield(p,'EnableRegen') && ~p.EnableRegen,absoluteLower(2:5,:)=0;end
normalized=min(absoluteUpper,max(absoluteLower,normalized));
best=normalized;
[bestCost,bestResidual,bestStates]=rollout(initial,best,t,p);
bestViolation=maxResidualViolation(bestResidual);
if bestViolation>p.ConstraintTolerance
    repaired=repairSequence(initial,best,t,p);
    [cost,c,states]=rollout(initial,repaired,t,p);
    violation=maxResidualViolation(c);
    if violation<bestViolation
        normalized=repaired;best=repaired;bestCost=cost;
        bestStates=states;bestViolation=violation;
    end
end
lastFlag=0; completed=0; slack=bestViolation;
qpOptions=optimoptions('quadprog','Algorithm','active-set','Display','off', ...
    'MaxIterations',p.QPMaxIterations,'ConstraintTolerance',1e-6, ...
    'OptimalityTolerance',1e-6);
for outer=1:p.SQPMaxIterations
    [H,g,C,residual]=linearize(initial,normalized,t,p);
    % One bounded relaxation permits recovery from a disturbed initial
    % condition. Nonlinear feasibility decides acceptance, not this slack.
    Hqp=zeros(nv+1,nv+1); Hqp(1:nv,1:nv)=H;
    Hqp(nv+1,nv+1)=2e4;
    gqp=[g;1e3];
    A=zeros(nc+2*N,nv+1); b=zeros(nc+2*N,1);
    A(1:nc,1:nv)=C; A(1:nc,end)=-1;
    b(1:nc)=-residual;
    previous=initial(18)/scale(1);
    for j=1:N
        row=nc+2*j-1; column=6*j-5;
        A(row,column)=1; A(row+1,column)=-1;
        current=normalized(1,j);
        interval=p.HorizonStep;
        if j==1, interval=p.OptimizationSampleTime; end
        rate=p.MaximumSteeringRate*interval/scale(1);
        if j>1
            A(row,column-6)=-1; A(row+1,column-6)=1;
            previous=normalized(1,j-1);
        end
        b(row)=rate-current+previous;
        b(row+1)=rate+current-previous;
    end
    trust=repmat([0.3;0.6*ones(4,1);0.6],N,1);
    lo=max(absoluteLower(:)-normalized(:),-trust);
    hi=min(absoluteUpper(:)-normalized(:),trust);
    initialSlack=max(0,max(residual))+1e-5;
    [change,~,flag]=quadprog(Hqp,gqp,A,b,[],[], ...
        [lo;0],[hi;max(0.25,initialSlack)], ...
        [zeros(nv,1);initialSlack],qpOptions);
    completed=outer; lastFlag=flag;
    if flag<0 || any(~isfinite(change)), break; end
    % A finite, linearly feasible iteration-limited QP supplies a direction;
    % nonlinear rollout decides whether the edited controls are acceptable.
    if max([A*change-b;[lo;0]-change;change-[hi;max(0.25,initialSlack)]])>1e-6,break;end
    slack=change(end);
    [baseCost,baseResidual]=rollout(initial,normalized,t,p);
    if ~isfinite(baseCost) || any(~isfinite(baseResidual))
        baseMerit=inf;
    else
        baseMerit=baseCost+1e5*sum(max(0,baseResidual).^2);
    end
    accepted=false;
    for lineSearch=0:3
        fraction=0.5^lineSearch;
        candidate=normalized+fraction*reshape(change(1:nv),6,N);
        [cost,c,states]=rollout(initial,candidate,t,p);
        violation=maxResidualViolation(c);
        if ~isfinite(cost) || any(~isfinite(c)) || any(~isfinite(states(:)))
            merit=inf;
        else
            merit=cost+1e5*sum(max(0,c).^2);
        end
        if isfinite(merit) && merit<=baseMerit
            normalized=candidate; accepted=true;
            if (violation<=p.ConstraintTolerance && ...
                    (bestViolation>p.ConstraintTolerance || cost<bestCost)) || ...
                    (bestViolation>p.ConstraintTolerance && violation<bestViolation)
                best=candidate; bestCost=cost;
                bestStates=states; bestViolation=violation;
            end
            break
        end
    end
    if ~accepted, break; end
end
fallback=false;
if bestViolation>p.ConstraintTolerance || ~all(isfinite(bestStates(:)))
    [backup,~,backupResidual,backupStates]=backupSequence(initial,t,p);
    backupViolation=maxResidualViolation(backupResidual);
    if all(isfinite(backupStates(:))) && ...
            (backupViolation<bestViolation || ~all(isfinite(bestStates(:))))
        best=backup;
    end
    fallback=true;
end
% Recompute the exact returned sequence, including the final QP/backup edit.
[bestCost,bestResidual,bestStates]=rollout(initial,best,t,p);
bestViolation=maxResidualViolation(bestResidual);
controls=best.*scale;
command=controls(:,1);
info=struct('Feasible',isfinite(bestCost) && bestViolation<=p.ConstraintTolerance, ...
    'ConstraintViolation',bestViolation,'ExitFlag',lastFlag, ...
    'SQPIterations',completed,'Slack',slack,'FallbackActive',fallback, ...
    'Cost',bestCost,'PredictedState',bestStates(:,end));
end

function violation=maxResidualViolation(residual)
if any(~isfinite(residual(:)))
    violation=inf;
else
    violation=max([0;residual(:)]);
end
end

function [H,g,C,residual]=linearize(initial,controls,t,p)
nv=96; nc=224;
H=1e-3*eye(nv); g=zeros(nv,1); C=zeros(nc,nv); residual=zeros(nc,1);
nx=numel(initial);sensitivity=zeros(nx,nv); state=initial;
stateScale=zeros(nx,1);stateScale(1:22)=p.StateScale;
if nx==26,stateScale(23:26)=100;end
for j=1:16
    u=controls(:,j).*p.ControlScale;
    [next,d]=mechanicalDriverActuatorPredictionOnTrack(state,u,t,p.HorizonStep,p);
    future=mechanicalDriverActuatorSampleTrajectory(t,next(6));
    c=[mechanicalDriverStageConstraints(next,u,future.Curvature, ...
        future.LeftWidth,future.RightWidth,d,p);next(5)-future.Speed];
    A=zeros(nx,nx); B=zeros(nx,6); cx=zeros(14,nx); cu=zeros(14,6);
    for column=1:nx
        epsilon=1e-4*stateScale(column);
        shifted=state; shifted(column)=shifted(column)+epsilon;
        [test,diag]=mechanicalDriverActuatorPredictionOnTrack(shifted,u,t,p.HorizonStep,p);
        sampled=mechanicalDriverActuatorSampleTrajectory(t,test(6));
        ci=[mechanicalDriverStageConstraints(test,u,sampled.Curvature, ...
            sampled.LeftWidth,sampled.RightWidth,diag,p);test(5)-sampled.Speed];
        A(:,column)=(test-next)/epsilon; cx(:,column)=(ci-c)/epsilon;
    end
    for column=1:6
        shifted=u; epsilon=1e-4*p.ControlScale(column);
        shifted(column)=shifted(column)+epsilon;
        [test,diag]=mechanicalDriverActuatorPredictionOnTrack(state,shifted,t,p.HorizonStep,p);
        sampled=mechanicalDriverActuatorSampleTrajectory(t,test(6));
        ci=[mechanicalDriverStageConstraints(test,shifted,sampled.Curvature, ...
            sampled.LeftWidth,sampled.RightWidth,diag,p);test(5)-sampled.Speed];
        B(:,column)=(test-next)/1e-4; cu(:,column)=(ci-c)/1e-4;
    end
    rows=(j-1)*14+(1:14); columns=(j-1)*6+(1:6);
    C(rows,:)=cx*sensitivity; C(rows,columns)=C(rows,columns)+cu;
    sensitivity=A*sensitivity;
    sensitivity(:,columns)=sensitivity(:,columns)+B;
    residual(rows)=c;
    speed=max(next(5),1);
    error=[next(1)-future.Offset;next(2)-future.HeadingOffset;next(3)/speed-future.Sideslip; ...
        next(5)-future.Speed;next(4)-future.YawRate];
    indices=[1,2,3,5,4]; weights=[p.PathWeight;p.HeadingWeight;p.SideslipWeight;p.SpeedWeight;p.HeadingWeight];
    E=sensitivity(indices,:)- ...
        [future.OffsetSlope;future.HeadingOffsetSlope;future.SideslipSlope;future.SpeedSlope;future.YawRateSlope]*sensitivity(6,:);
    E(3,:)=sensitivity(3,:)/speed-future.SideslipSlope*sensitivity(6,:);
    if next(5)>1,E(3,:)=E(3,:)-next(3)*sensitivity(5,:)/speed^2;end
    H=H+E.'*(weights.*E); g=g+E.'*(weights.*error);
    g=g-p.ProgressWeight*sensitivity(6,:).'/16;
    state=next;
end
for j=1:16
    for control=1:6
        if j==1 && control>1,continue;end
        row=zeros(1,nv); index=(j-1)*6+control; row(index)=1;
        prior=0;
        if j>1, row(index-6)=-1; end
        if j==1 && control==1, prior=initial(18)/p.ControlScale(1); end
        weight=p.ControlRateWeights(control);
        H=H+weight*(row.'*row);
        g=g+weight*row.'*(row*controls(:)-prior);
    end
end
H=(H+H.')/2;
end

function [cost,residual,states]=rollout(initial,controls,t,p)
states=zeros(numel(initial),16); residual=zeros(224,1); state=initial; cost=0;
previous=[initial(18)/p.ControlScale(1);controls(2:6,1)];
for j=1:16
    u=controls(:,j).*p.ControlScale;
    [state,d]=mechanicalDriverActuatorPredictionOnTrack(state,u,t,p.HorizonStep,p);
    future=mechanicalDriverActuatorSampleTrajectory(t,state(6));
    rows=(j-1)*14+(1:14);
    residual(rows)=[mechanicalDriverStageConstraints(state,u,future.Curvature, ...
        future.LeftWidth,future.RightWidth,d,p);state(5)-future.Speed];
    error=[state(1)-future.Offset;state(2)-future.HeadingOffset; ...
        state(3)/max(state(5),1)-future.Sideslip;state(5)-future.Speed;state(4)-future.YawRate];
    weights=[p.PathWeight;p.HeadingWeight;p.SideslipWeight;p.SpeedWeight;p.HeadingWeight];
    change=controls(:,j)-previous;
    cost=cost+0.5*sum(weights.*error.^2)+ ...
        0.5*sum(p.ControlRateWeights.*change.^2)-p.ProgressWeight*state(6)/16;
    previous=controls(:,j); states(:,j)=state;
end
end

function [controls,cost,c,states]=backupSequence(initial,t,p)
controls=zeros(6,16); state=initial;
for j=1:16
    u=mechanicalDriverActuatorBackupCommand(state,t,p,p.HorizonStep);
    controls(:,j)=u./p.ControlScale;
    [state,~]=mechanicalDriverActuatorPredictionOnTrack(state,u,t,p.HorizonStep,p);
end
[cost,c,states]=rollout(initial,controls,t,p);
end

function controls=repairSequence(initial,controls,t,p)
% Project an infeasible warm sequence through the same actuator constraints
% and predicted transient loads. This supplies an accelerating feasible seed
% at launch, instead of depending on a zero-speed backup to leave standstill.
state=initial;
for j=1:16
    u=controls(:,j).*p.ControlScale;
    for attempt=1:3
        [candidate,d]=mechanicalDriverActuatorPredictionOnTrack(state,u,t,p.HorizonStep,p);
        future=mechanicalDriverActuatorSampleTrajectory(t,candidate(6));
        c=mechanicalDriverStageConstraints(candidate,u,future.Curvature, ...
            future.LeftWidth,future.RightWidth,d,p);
        if max(c)<=p.ConstraintTolerance,break;end
        brake=d.Allocation.BrakeTorque; torqueScale=p.GearProduct/p.TireRadius;
        u(2:5)=min((d.Capacity+brake/p.TireRadius)/torqueScale, ...
            max((-d.Capacity+brake/p.TireRadius)/torqueScale,u(2:5)));
    end
    controls(:,j)=u./p.ControlScale;
    [state,~]=mechanicalDriverActuatorPredictionOnTrack(state,u,t,p.HorizonStep,p);
end
end


