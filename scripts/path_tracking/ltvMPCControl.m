function [controls,info]=ltvMPCControl(initial,previous,warm,t,config)
%LTVMPCCONTROL Condensed, convex QP; one solve, no nonlinear shooting.
% Twelve stages, five states, two inputs and one normalized constraint slack.
%#codegen
N=12;nv=24;nc=168;p=config.Prediction;o=config.Options;
scale=[0.5;8];Q=diag(o.StateWeights);R=diag(o.ControlWeights);
H=zeros(25);g=zeros(25,1);C=zeros(nc,25);b=zeros(nc,1);
S=zeros(5,nv);base=initial;
lower=repmat([-config.MaximumSteeringAngle;-config.MaximumDeceleration]./scale,N,1);
upper=repmat([config.MaximumSteeringAngle;config.MaximumAcceleration]./scale,N,1);
seed=warm./scale;
last=previous;
for j=1:N
    v=max(o.MinimumModelSpeed,t.Speed(j));k=t.Curvature(j);
    [A,B]=ltvMPCDiscreteModel(t.Speed(j),k,config);
    columns=2*j-1:2*j;
    base=A*base;S=A*S;S(:,columns)=S(:,columns)+B*diag(scale);
    beta=p.RearDistance*k-p.Mass*p.FrontDistance*v*v*k/(p.Wheelbase*p.RearStiffness);
    delta=p.Wheelbase*k+p.Mass*v*v*k/p.Wheelbase* ...
        (p.RearDistance/p.FrontStiffness-p.FrontDistance/p.RearStiffness);
    reference=[0;-beta;beta*t.Speed(j);k*t.Speed(j);t.Speed(j)];
    target=[delta;t.Acceleration(j)]./scale;
    H(1:nv,1:nv)=H(1:nv,1:nv)+2*(S.'*Q*S);
    g(1:nv)=g(1:nv)+2*S.'*Q*(base-reference);
    H(columns,columns)=H(columns,columns)+2*R;
    g(columns)=g(columns)-2*R*target;
    D=zeros(2,nv);D(:,columns)=eye(2);constant=zeros(2,1);
    if j==1,constant=previous./scale;else,D(:,columns-2)=-eye(2);end
    W=diag(o.ControlRateWeights);
    H(1:nv,1:nv)=H(1:nv,1:nv)+2*D.'*W*D;
    g(1:nv)=g(1:nv)-2*D.'*W*constant;
    row=14*(j-1);
    % Four tire outer edges in the local Frenet frame, including curvature.
    corners=[p.FrontDistance,config.FrontHalfEnvelope; ...
        p.FrontDistance,-config.FrontHalfEnvelope; ...
        -p.RearDistance,config.RearHalfEnvelope; ...
        -p.RearDistance,-config.RearHalfEnvelope];
    for corner=1:4
        projection=[1,corners(corner,1),0,0,0];
        offset=corners(corner,2)-0.5*k*corners(corner,1)^2;
        C(row+2*corner-1,1:nv)=projection*S;
        C(row+2*corner,1:nv)=-projection*S;
        b(row+2*corner-1)=t.LeftWidth(j)-config.BoundaryReserve-offset-projection*base;
        b(row+2*corner)=t.RightWidth(j)-config.BoundaryReserve+offset+projection*base;
    end
    lateral=[0,0,-(p.FrontStiffness+p.RearStiffness)/(p.Mass*v), ...
        (p.RearStiffness*p.RearDistance-p.FrontStiffness*p.FrontDistance)/(p.Mass*v),0];
    lateralMap=lateral*S;lateralMap(columns(1))=lateralMap(columns(1))+p.FrontStiffness/p.Mass*scale(1);
    C(row+9,1:nv)=lateralMap/o.MaximumLateralAcceleration;
    C(row+10,1:nv)=-C(row+9,1:nv);
    b(row+9)=1-lateral*base/o.MaximumLateralAcceleration;
    b(row+10)=1+lateral*base/o.MaximumLateralAcceleration;
    C(row+11,1:nv)=S(5,:)/5;C(row+12,1:nv)=-S(5,:)/5;
    b(row+11)=(t.Speed(j)+0.5-base(5))/5;b(row+12)=base(5)/5;
    C(row+1:row+12,end)=-1;
    % Steering slew is hard. Only physical prediction constraints are soft.
    C(row+13,columns(1))=scale(1);C(row+14,columns(1))=-scale(1);
    interval=o.HorizonStep;
    if j==1
        interval=o.OptimizationSampleTime;
        b(row+13)=config.MaximumSteeringRate*interval+previous(1);
        b(row+14)=config.MaximumSteeringRate*interval-previous(1);
    else
        C(row+13,columns(1)-2)=-scale(1);C(row+14,columns(1)-2)=scale(1);
        b(row+13:row+14)=config.MaximumSteeringRate*interval;
    end
    seed(:,j)=min(upper(columns),max(lower(columns),seed(:,j)));
    seed(1,j)=min(last(1)+config.MaximumSteeringRate*interval, ...
        max(last(1)-config.MaximumSteeringRate*interval,seed(1,j)*scale(1)))/scale(1);
    last=seed(:,j).*scale;
end
H(end,end)=2*o.SlackWeight;g(end)=o.SlackLinearWeight;
H=0.5*(H+H.')+1e-8*eye(25);
startingSlack=max(0,max(C(:,1:nv)*seed(:)-b))+1e-6;
solver=optimoptions('quadprog','Algorithm','active-set','Display','off', ...
    'MaxIterations',o.QPMaxIterations,'ConstraintTolerance',o.ConstraintTolerance, ...
    'OptimalityTolerance',1e-6);
[solution,~,flag,output]=quadprog(H,g,C,b,[],[],[lower;0],[upper;10], ...
    [seed(:);min(10,startingSlack)],solver);
usable=numel(solution)==25 && all(isfinite(solution)) && flag>0;
slack=realmax;
controls=warm;
if usable
    residual=C*solution-b;
    hvVec=[0;residual;lower-solution(1:nv);solution(1:nv)-upper];
    if any(~isfinite(hvVec)),hardViolation=inf;else,hardViolation=max(hvVec);end
    slack=solution(end);
    usable=hardViolation<=10*o.ConstraintTolerance && slack<=o.MaximumSlack;
    if usable,controls=reshape(solution(1:nv),2,N).*scale;end
end
fallback=~usable;
if fallback
    delta=atan(p.Wheelbase*t.Curvature(1))-1.8*initial(2)-atan2(4*initial(1),max(initial(5),1)) ...
        -0.05*(initial(4)-initial(5)*t.Curvature(1));
    acceleration=t.Acceleration(1)+2*(t.Speed(1)-initial(5));
    acceleration=min(acceleration,2*(min(t.Speed)-initial(5)));
    controls=repmat([min(config.MaximumSteeringAngle,max(-config.MaximumSteeringAngle,delta)); ...
        min(config.MaximumAcceleration,max(-config.MaximumDeceleration,acceleration))],1,N);
end
returned=controls./scale;
violVec=[0;C(:,1:nv)*returned(:)-b];
if any(~isfinite(violVec)),violation=inf;else,violation=max(violVec);end
info=struct('Feasible',usable && violation<=o.ConstraintTolerance, ...
    'ConstraintViolation',violation,'ExitFlag',double(flag), ...
    'Iterations',double(output.iterations),'Slack',slack,'FallbackActive',fallback);
end
