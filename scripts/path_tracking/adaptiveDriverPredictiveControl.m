function [steering, acceleration, controls, info] = adaptiveDriverPredictiveControl( ...
    initial, previousSteering, warmControls, trajectory, powertrain, config)
%ADAPTIVEDRIVERPREDICTIVECONTROL Joint constrained bicycle-model tracking.
%   State = [cross-track error; vehicle-minus-path heading; lateral speed;
%   yaw rate; longitudinal speed]. Controls are rack angle and acceleration.
%   Two successive linearizations form condensed convex shooting problems.
%   A bounded projected-gradient solver minimizes trajectory/state error,
%   control increments and predicted envelope/lateral-capacity violations.
%   Fixed dimensions and bounded iterations permit MATLAB Function codegen.
N = 16;
nv = 2*N;
p = config.Prediction;
dt = p.HorizonStep;
scale = [config.MaximumSteeringAngle; config.MaximumDeceleration];
controls = warmControls;
if all(abs(controls(:))<1e-12)
    distance=0;
    for j=1:N
        [k,v,a] = sample(trajectory,distance);
        controls(:,j) = [steadySteering(v,k,p); a];
        distance=distance+max(v,initial(5))*dt;
    end
end
normalized = controls./scale;
last = previousSteering/scale(1);
lower = -ones(2,N);
upper = ones(2,N);
upper(2,:) = config.MaximumAcceleration/scale(2);
normalized = project(normalized,lower,upper,last,config,dt);
for outer=1:2
    H = zeros(nv,nv);
    g = zeros(nv,1);
    % Four tire-envelope sides, speed ceiling, and both signed ay limits.
    C = zeros(7*N,nv);
    residual = zeros(7*N,1);
    weights = zeros(7*N,1);
    sensitivity = zeros(5,nv);
    state = initial;
    distance = 0;
    for j=1:N
        [k,vref,aref,left,right] = sample(trajectory,distance);
        u = normalized(:,j).*scale;
        [next,ay] = predict(state,u,k,dt,p);
        A=zeros(5,5); B=zeros(5,2); ayX=zeros(1,5); ayU=zeros(1,2);
        perturb=[1e-3;1e-4;1e-3;1e-4;1e-2];
        for column=1:5
            shifted=state; shifted(column)=shifted(column)+perturb(column);
            [test,ayTest]=predict(shifted,u,k,dt,p);
            A(:,column)=(test-next)/perturb(column);
            ayX(column)=(ayTest-ay)/perturb(column);
        end
        for column=1:2
            shifted=u; shifted(column)=shifted(column)+1e-3*scale(column);
            [test,ayTest]=predict(state,shifted,k,dt,p);
            B(:,column)=(test-next)/1e-3;
            ayU(column)=(ayTest-ay)/1e-3;
        end
        aySensitivity=ayX*sensitivity;
        columns=2*j-1:2*j;
        aySensitivity(columns)=aySensitivity(columns)+ayU;
        sensitivity=A*sensitivity;
        sensitivity(:,columns)=sensitivity(:,columns)+B;
        beta=steadyBeta(vref,k,p);
        desired=[0;-atan(beta);vref*beta;vref*k;vref];
        Q=p.StateWeights;
        if j==N
            Q=3*Q;
        end
        error=next-desired;
        H=H+sensitivity.'*(Q.*sensitivity);
        g=g+sensitivity.'*(Q.*error);
        H(columns,columns)=H(columns,columns)+diag(p.ControlWeights);
        g(columns)=g(columns)+p.ControlWeights.* ...
            (normalized(:,j)-[steadySteering(vref,k,p);aref]./scale);
        row=(j-1)*7;
        axle=[p.FrontDistance;p.FrontDistance;-p.RearDistance;-p.RearDistance];
        sides=[1;-1;1;-1];
        half=[config.FrontHalfEnvelope;config.FrontHalfEnvelope; ...
            config.RearHalfEnvelope;config.RearHalfEnvelope];
        widths=[left;right;left;right];
        for corner=1:4
            side=sides(corner); arm=axle(corner);
            offset=next(1)+arm*sin(next(2))-0.5*k*arm^2;
            residual(row+corner)=side*offset+half(corner)*cos(next(2)) ...
                +config.BoundaryReserve-widths(corner);
            direction=[side, side*arm*cos(next(2))-half(corner)*sin(next(2)),0,0,0];
            C(row+corner,:)=direction*sensitivity;
            weights(row+corner)=p.BoundaryWeight;
        end
        residual(row+5)=next(5)-vref;
        C(row+5,:)=sensitivity(5,:);
        weights(row+5)=24;
        residual(row+6)=ay-config.LateralAccelerationLimit;
        residual(row+7)=-ay-config.LateralAccelerationLimit;
        C(row+6,:)=aySensitivity;
        C(row+7,:)=-aySensitivity;
        weights(row+6:row+7)=p.LateralLimitWeight;
        elapsed=config.ControlSampleTime+(j-1)*dt;
        [lo,hi] = adaptiveDriverLongitudinalBounds(state(5),u(2),ay, ...
            powertrain.BatterySOC,powertrain.MotorTorqueActual,elapsed,p);
        lower(2,j)=max(-config.MaximumDeceleration,lo)/scale(2);
        upper(2,j)=min(config.MaximumAcceleration,hi)/scale(2);
        state=next;
        distance=distance+max(0.1,next(5))*dt;
    end
    % Rack-angle increments are part of the objective and constrained below.
    for j=1:N
        row=zeros(1,nv); row(2*j-1)=1;
        prior=last;
        if j>1
            row(2*j-3)=-1;
            prior=0;
        end
        H=H+p.SteeringIncrementWeight*(row.'*row);
        g=g+p.SteeringIncrementWeight*row.'*(row*normalized(:)-prior);
    end
    diagonal=max(diag(H)+sum(weights.*C.^2,1).',1e-4);
    root=sqrt(diagonal);
    scaledH=H./(root*root.');
    scaledC=C./root.';
    lipschitz=max(sum(abs(scaledH),2)+ ...
        abs(scaledC).'* (weights.*sum(abs(scaledC),2)));
    step=1/max(lipschitz,1);
    change=zeros(nv,1);
    base=normalized;
    for iteration=1:p.SolverIterations
        gradient=H*change+g+C.'*(weights.*max(0,residual+C*change));
        candidate=base+reshape(change-step*gradient./diagonal,2,N);
        candidate=project(candidate,lower,upper,last,config,dt);
        change=candidate(:)-base(:);
    end
    normalized=base+reshape(change,2,N);
end
controls=normalized.*scale;
steering=controls(1,1);
acceleration=controls(2,1);
info=struct('PredictedSpeed',state(5),'PredictedLateralError',state(1));
end

function normalized=project(normalized,lower,upper,last,config,dt)
normalized=min(upper,max(lower,normalized));
previous=last;
for j=1:16
    interval=dt;
    if j==1
        interval=config.ControlSampleTime;
    end
    slew=config.MaximumSteeringRate*interval/config.MaximumSteeringAngle;
    normalized(1,j)=min(previous+slew,max(previous-slew,normalized(1,j)));
    previous=normalized(1,j);
end
end

function [next,ay]=predict(state,u,k,dt,p)
v=max(state(5),0.5);
nextV=max(0,state(5)+dt*u(2));
modelV=max(3,0.5*(v+max(nextV,0.5)));
capacity=sqrt(max(0.05,1-(u(2)/max(p.Friction*p.Gravity,1))^2));
Cf=p.FrontStiffness*capacity;
Cr=p.RearStiffness*capacity;
a=p.FrontDistance; b=p.RearDistance;
A11=-(Cf+Cr)/(p.Mass*modelV);
A12=(-a*Cf+b*Cr)/(p.Mass*modelV)-modelV;
A21=(-a*Cf+b*Cr)/(p.YawInertia*modelV);
A22=-(a*a*Cf+b*b*Cr)/(p.YawInertia*modelV);
lhs=[1-dt*A11,-dt*A12;-dt*A21,1-dt*A22];
rhs=state(3:4)+dt*[Cf/p.Mass;a*Cf/p.YawInertia]*u(1);
dynamic=lhs\rhs;
blend=min(1,max(0,v/3));
kinematicYaw=0.5*(v+nextV)*tan(u(1))/p.Wheelbase;
dynamic=blend*dynamic+(1-blend)*[b*kinematicYaw;kinematicYaw];
heading=state(2);
stationSpeed=0.5*(v+nextV)*cos(heading)-0.5*(state(3)+dynamic(1))*sin(heading);
stationSpeed=stationSpeed/max(0.5,1-k*state(1));
next=state;
next(1)=state(1)+dt*(0.5*(v+nextV)*sin(heading)+ ...
    0.5*(state(3)+dynamic(1))*cos(heading));
next(2)=state(2)+dt*(0.5*(state(4)+dynamic(2))-k*stationSpeed);
next(3:4)=dynamic;
next(5)=nextV;
ay=(dynamic(1)-state(3))/dt+modelV*dynamic(2);
end

function beta=steadyBeta(v,k,p)
beta=(p.RearDistance-p.Mass*p.FrontDistance*v^2/ ...
    (p.Wheelbase*p.RearStiffness))*k;
end

function steering=steadySteering(v,k,p)
steering=atan(p.Wheelbase*k)+p.Mass*v^2*k/p.Wheelbase* ...
    (p.RearDistance/p.FrontStiffness-p.FrontDistance/p.RearStiffness);
end

function [k,v,a,left,right]=sample(t,distance)
coordinate=min(127,max(0,distance/t.Spacing));
index=min(127,floor(coordinate)+1);
f=coordinate-index+1;
k=t.Curvature(index)+f*(t.Curvature(index+1)-t.Curvature(index));
v=t.Speed(index)+f*(t.Speed(index+1)-t.Speed(index));
a=t.Acceleration(index)+f*(t.Acceleration(index+1)-t.Acceleration(index));
left=t.LeftWidth(index)+f*(t.LeftWidth(index+1)-t.LeftWidth(index));
right=t.RightWidth(index)+f*(t.RightWidth(index+1)-t.RightWidth(index));
end
