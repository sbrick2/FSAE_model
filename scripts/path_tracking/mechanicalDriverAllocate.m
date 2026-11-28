function a = mechanicalDriverAllocate(request,capacity,motorSpeed,previousCommand,soc,dt,p)
%MECHANICALDRIVERALLOCATE Shared actuator constraints for driver and controller.
% Request = [total wheel Fx; differential-drive yaw moment]. Hydraulic brakes
% retain their installed fixed proportions; motor torques are independent.
%#codegen
% Optimize the four motor torques and ONE hydraulic pressure together.
% Splitting each motor into positive/negative parts makes battery limits
% linear. This also permits motor compensation on an unloaded wheel without
% incorrectly giving the fixed hydraulic circuit four independent pressures.
step=p.TorqueRate*max(dt,0); torqueLimit=p.MotorTorqueLimit;
lower=max(-torqueLimit,previousCommand-step);
upper=min(torqueLimit,previousCommand+step);
regen=(~isfield(p,'EnableRegen') || p.EnableRegen) && soc<p.SOCUpperLimit;
forceMap=[p.GearProduct*torqueLimit/p.TireRadius*eye(4), ...
    -p.GearProduct*torqueLimit/p.TireRadius*eye(4), ...
    -p.BrakeMaxTorque/p.TireRadius];
torqueMap=torqueLimit*[eye(4),-eye(4),zeros(4,1)];
forceScale=p.Mass*p.Gravity;
requestMap=[sum(forceMap,1)/forceScale; ...
    -p.CornerY.'*forceMap/(forceScale*p.Wheelbase)];
target=request./[forceScale;forceScale*p.Wheelbase];
weights=[p.ForceWeight;p.YawWeight];
H=requestMap.'*(weights.*requestMap)+p.Regularization*eye(9);
H=(H+H.')/2;
g=-requestMap.'*(weights.*target)+1e-7*[ones(8,1);0];
forward=max(motorSpeed,0); reverse=max(-motorSpeed,0);
driveRow=torqueLimit*[forward.'/p.InverterEfficiency, ...
    reverse.'/p.InverterEfficiency,0]/max(p.DrivePowerLimit,p.PowerEpsilon);
regenRow=torqueLimit*[reverse.'*p.InverterEfficiency, ...
    forward.'*p.InverterEfficiency,0]/max(p.RegenPowerLimit,p.PowerEpsilon);
A=[forceMap/forceScale;-forceMap/forceScale; ...
    torqueMap/torqueLimit;-torqueMap/torqueLimit;driveRow;regenRow];
b=[capacity/forceScale;capacity/forceScale;upper/torqueLimit; ...
    -lower/torqueLimit;1;1];
bound=ones(9,1);
if ~regen
    bound(1:4)=double(motorSpeed>=0);
    bound(5:8)=double(motorSpeed<0);
end
bound(1:4)=bound(1:4).*double(motorSpeed<p.MotorSpeedLimit);
bound(5:8)=bound(5:8).*double(motorSpeed>-p.MotorSpeedLimit);
initial=[max(previousCommand,0)/torqueLimit; ...
    max(-previousCommand,0)/torqueLimit;0];
opts=optimoptions('quadprog','Algorithm','active-set','Display','off', ...
    'MaxIterations',200,'ConstraintTolerance',1e-10,'OptimalityTolerance',1e-9);
% Remove disabled motor directions rather than giving the active-set QP
% coincident zero lower/upper bounds. Those redundant bounds can cycle even
% in this strictly convex allocator and corrupt the shooting flow map.
available=zeros(9,1);count=0;
for index=1:9
    if bound(index)>0,count=count+1;available(count)=index;end
end
indices=available(1:count);
% An unloaded tire has exactly zero force capacity. Express its force as
% one equality rather than two opposing active inequalities. The generated
% active-set solver otherwise cycles at this degenerate working set.
zeroWheels=find(capacity==0);
keep=true(size(b));keep(zeroWheels)=false;keep(zeroWheels+4)=false;
Aeq=forceMap(zeroWheels,indices)/forceScale;
decision=zeros(9,1);
usable=false;
flag=-2;
if count>0
    [reduced,~,flag,~,multipliers]=quadprog(H(indices,indices),g(indices),A(keep,indices),b(keep), ...
        Aeq,zeros(numel(zeroWheels),1),zeros(count,1),bound(indices),initial(indices),opts);
    if numel(reduced)==count && all(isfinite(reduced))
        decision(indices)=reduced;
        primalVec=[0;A*decision-b;-decision;decision-bound];
        if any(~isfinite(primalVec)),primal=inf;else,primal=max(primalVec);end
        if flag>0
            usable=primal<=1e-8;
        elseif flag==0 && isstruct(multipliers) && ...
                numel(multipliers.ineqlin)==sum(keep) && ...
                numel(multipliers.eqlin)==numel(zeroWheels) && ...
                numel(multipliers.lower)==count && ...
                numel(multipliers.upper)==count
            stationarity=H(indices,:)*decision+g(indices)+A(keep,indices).'*multipliers.ineqlin+ ...
                Aeq.'*multipliers.eqlin- ...
                multipliers.lower+multipliers.upper;
            complementarity=max([abs(multipliers.ineqlin.*(A(keep,:)*decision-b(keep))); ...
                abs(multipliers.lower.*reduced);abs(multipliers.upper.*(reduced-bound(indices)))]);
            % An iteration-limit status alone is not evidence of zero actuator capacity.
            % Retain a finite feasible iterate only when its independently checked KKT
            % residual is small. A failed/infeasible QP remains a reported allocation
            % failure; the planner's physical residual checks still reject it.
            certified=primal<=1e-8 && all(isfinite(stationarity)) && ...
                norm(stationarity,inf)<=1e-7 && isfinite(complementarity) && ...
                complementarity<=1e-7;
            usable=certified;
        end
    end
end
if ~usable
    decision=zeros(9,1);
end
motor=torqueMap*decision;
brake=p.BrakeMaxTorque*decision(9);
force=forceMap*decision;
regeneration=max(0,-motor);
positivePower=sum(max(motor.*motorSpeed,0))/p.InverterEfficiency;
negativePower=-sum(min(motor.*motorSpeed,0))*p.InverterEfficiency;
power=positivePower-negativePower;
powerActive=positivePower>=0.999*p.DrivePowerLimit || ...
    negativePower>=0.999*p.RegenPowerLimit;
violVec=[0;A*decision-b;-decision;decision-bound];
if any(~isfinite(violVec)),violation=inf;else,violation=max(violVec);end
unconstrained=request(1)/4-p.CornerY*request(2)/max(sum(p.CornerY.^2),1e-9);
limited=~usable || abs(sum(force)-request(1))>1 || ...
    abs(-p.CornerY.'*force-request(2))>1;
moment=-p.CornerY.'*force;
a=struct('MotorTorque',motor,'BrakeTorque',brake,'RegenTorque',regeneration, ...
    'Power',power,'WheelForce',force,'YawMoment',moment, ...
    'ForceResidual',sum(force)-request(1),'YawResidual',moment-request(2), ...
    'UnconstrainedTorque',unconstrained*p.TireRadius/p.GearProduct, ...
    'RegenActive',regen,'PowerActive',powerActive,'Limited',limited, ...
    'ExitFlag',flag,'ConstraintViolation',violation);
end
