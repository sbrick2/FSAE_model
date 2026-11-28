function [command,controls,info] = mechanicalDriverNMPC(initial,warm,t,p)
%MECHANICALDRIVERNMPC Joint path, speed and force optimization on two tracks.
% Fixed 16 stages, 48 controls, bounded SQP work and a convex QP subproblem.
% Progress is rewarded directly. Reference path/speed are guides; only the
% terminal speed is bounded. Every accepted sequence is rolled out again
% through the nonlinear tire/suspension/actuator model after the final edit.
%#codegen
N=16; nv=48; nc=13*N+1;
scale=p.ControlScale;
normalized=warm./scale;
if all(abs(warm(:))<1e-12)
    distance=0;
    for j=1:N
        target=mechanicalDriverSampleTrajectory(t,distance);
        normalized(:,j)=target.Control./scale;
        distance=distance+max(1,target.Speed)*p.HorizonStep;
    end
end
absoluteLower=repmat([-p.MaximumSteeringAngle;-3*p.Mass*p.Gravity; ...
    -2*p.Mass*p.Gravity*p.Wheelbase]./scale,1,N);
absoluteUpper=-absoluteLower;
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
        row=nc+2*j-1; column=3*j-2;
        A(row,column)=1; A(row+1,column)=-1;
        current=normalized(1,j);
        interval=p.HorizonStep;
        if j==1, interval=p.OptimizationSampleTime; end
        rate=p.MaximumSteeringRate*interval/scale(1);
        if j>1
            A(row,column-3)=-1; A(row+1,column-3)=1;
            previous=normalized(1,j-1);
        end
        b(row)=rate-current+previous;
        b(row+1)=rate+current-previous;
    end
    trust=repmat([0.3;0.6;0.6],N,1);
    lo=max(absoluteLower(:)-normalized(:),-trust);
    hi=min(absoluteUpper(:)-normalized(:),trust);
    initialSlack=max(0,max(residual))+1e-5;
    [change,~,flag]=quadprog(Hqp,gqp,A,b,[],[], ...
        [lo;0],[hi;max(0.25,initialSlack)], ...
        [zeros(nv,1);initialSlack],qpOptions);
    completed=outer; lastFlag=flag;
    if flag<=0 || any(~isfinite(change)), break; end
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
        candidate=normalized+fraction*reshape(change(1:nv),3,N);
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
nv=48; nc=209;
H=1e-3*eye(nv); g=zeros(nv,1); C=zeros(nc,nv); residual=zeros(nc,1);
sensitivity=zeros(22,nv); state=initial;
for j=1:16
    u=controls(:,j).*p.ControlScale;
    [next,d]=mechanicalDriverPredictionOnTrack(state,u,t,p.HorizonStep,p);
    future=mechanicalDriverSampleTrajectory(t,next(6));
    c=mechanicalDriverStageConstraints(next,u,future.Curvature, ...
        future.LeftWidth,future.RightWidth,d,p);
    A=zeros(22,22); B=zeros(22,3); cx=zeros(13,22); cu=zeros(13,3);
    for column=1:22
        epsilon=1e-4*p.StateScale(column);
        shifted=state; shifted(column)=shifted(column)+epsilon;
        [test,diag]=mechanicalDriverPredictionOnTrack(shifted,u,t,p.HorizonStep,p);
        sampled=mechanicalDriverSampleTrajectory(t,test(6));
        ci=mechanicalDriverStageConstraints(test,u,sampled.Curvature, ...
            sampled.LeftWidth,sampled.RightWidth,diag,p);
        A(:,column)=(test-next)/epsilon; cx(:,column)=(ci-c)/epsilon;
    end
    for column=1:3
        shifted=u; epsilon=1e-4*p.ControlScale(column);
        shifted(column)=shifted(column)+epsilon;
        [test,diag]=mechanicalDriverPredictionOnTrack(state,shifted,t,p.HorizonStep,p);
        sampled=mechanicalDriverSampleTrajectory(t,test(6));
        ci=mechanicalDriverStageConstraints(test,shifted,sampled.Curvature, ...
            sampled.LeftWidth,sampled.RightWidth,diag,p);
        B(:,column)=(test-next)/1e-4; cu(:,column)=(ci-c)/1e-4;
    end
    rows=(j-1)*13+(1:13); columns=(j-1)*3+(1:3);
    C(rows,:)=cx*sensitivity; C(rows,columns)=C(rows,columns)+cu;
    sensitivity=A*sensitivity;
    sensitivity(:,columns)=sensitivity(:,columns)+B;
    residual(rows)=c;
    speed=max(next(5),1);
    error=[next(1)-future.Offset;next(2)-future.HeadingOffset;next(3)/speed;next(5)-future.Speed];
    indices=[1,2,3,5]; weights=[p.PathWeight;p.HeadingWeight;p.SideslipWeight;p.SpeedWeight];
    E=sensitivity(indices,:)- ...
        [future.OffsetSlope;future.HeadingOffsetSlope;0;future.SpeedSlope]*sensitivity(6,:);
    E(3,:)=sensitivity(3,:)/speed;
    if next(5)>1,E(3,:)=E(3,:)-next(3)*sensitivity(5,:)/speed^2;end
    H=H+E.'*(weights.*E); g=g+E.'*(weights.*error);
    g=g-p.ProgressWeight*sensitivity(6,:).'/16;
    state=next;
end
terminal=mechanicalDriverSampleTrajectory(t,state(6));
residual(end)=state(5)-terminal.Speed-1;
C(end,:)=sensitivity(5,:)-terminal.SpeedSlope*sensitivity(6,:);
for j=1:16
    for control=1:3
        if j==1 && control>1,continue;end
        row=zeros(1,nv); index=(j-1)*3+control; row(index)=1;
        prior=0;
        if j>1, row(index-3)=-1; end
        if j==1 && control==1, prior=initial(18)/p.ControlScale(1); end
        weight=p.ControlRateWeights(control);
        H=H+weight*(row.'*row);
        g=g+weight*row.'*(row*controls(:)-prior);
    end
end
H=(H+H.')/2;
end

function [cost,residual,states]=rollout(initial,controls,t,p)
states=zeros(22,16); residual=zeros(209,1); state=initial; cost=0;
previous=[initial(18)/p.ControlScale(1);controls(2:3,1)];
for j=1:16
    u=controls(:,j).*p.ControlScale;
    [state,d]=mechanicalDriverPredictionOnTrack(state,u,t,p.HorizonStep,p);
    future=mechanicalDriverSampleTrajectory(t,state(6));
    rows=(j-1)*13+(1:13);
    residual(rows)=mechanicalDriverStageConstraints(state,u,future.Curvature, ...
        future.LeftWidth,future.RightWidth,d,p);
    error=[state(1)-future.Offset;state(2)-future.HeadingOffset; ...
        state(3)/max(state(5),1);state(5)-future.Speed];
    weights=[p.PathWeight;p.HeadingWeight;p.SideslipWeight;p.SpeedWeight];
    change=controls(:,j)-previous;
    cost=cost+0.5*sum(weights.*error.^2)+ ...
        0.5*sum(p.ControlRateWeights.*change.^2)-p.ProgressWeight*state(6)/16;
    previous=controls(:,j); states(:,j)=state;
end
terminal=mechanicalDriverSampleTrajectory(t,state(6));
residual(end)=state(5)-terminal.Speed-1;
end

function [controls,cost,c,states]=backupSequence(initial,t,p)
controls=zeros(3,16); state=initial;
for j=1:16
    target=mechanicalDriverSampleTrajectory(t,state(6));
    rack=atan(p.Wheelbase*target.Curvature)-0.25*(state(1)-target.Offset)- ...
        0.6*(state(2)-target.HeadingOffset);
    rack=min(p.MaximumSteeringAngle,max(-p.MaximumSteeringAngle,rack));
    preview=mechanicalDriverSampleTrajectory(t,state(6)+max(t.Spacing,state(5)*p.HorizonStep));
    demand=p.Mass*min(4,max(-2*p.Gravity,2*(preview.Speed-state(5))));
    moment=-2*p.YawInertia*(state(4)-state(5)*target.Curvature);
    [~,d]=mechanicalDriverDynamics(state,[rack;demand;moment], ...
        target.Curvature,target.Heading,p,p.HorizonStep);
    u=[rack;sum(d.Allocation.WheelForce);d.Allocation.YawMoment];
    controls(:,j)=u./p.ControlScale;
    [state,~]=mechanicalDriverPredictionOnTrack(state,u,t,p.HorizonStep,p);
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
        [candidate,d]=mechanicalDriverPredictionOnTrack(state,u,t,p.HorizonStep,p);
        future=mechanicalDriverSampleTrajectory(t,candidate(6));
        c=mechanicalDriverStageConstraints(candidate,u,future.Curvature, ...
            future.LeftWidth,future.RightWidth,d,p);
        if max(c)<=p.ConstraintTolerance,break;end
        u(2)=sum(d.Allocation.WheelForce);u(3)=d.Allocation.YawMoment;
    end
    controls(:,j)=u./p.ControlScale;
    [state,~]=mechanicalDriverPredictionOnTrack(state,u,t,p.HorizonStep,p);
end
end
