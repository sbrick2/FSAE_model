function J=mechanicalDriverWheelJacobian(x,d,p)
%MECHANICALDRIVERWHEELJACOBIAN Coupled stiff tire/wheel Jacobian for IMEX flow.
% Coordinates are vx, vy, yaw rate and four wheel angular speeds. Loads,
% camber, steering and the motor slew ramp are frozen only in this Jacobian.
%#codegen
cs=cos(d.SteerAngle);sn=sin(d.SteerAngle);
ground=d.GroundSpeed;
lateral=-sn.*(x(5)-x(4)*p.CornerY)+cs.*(x(3)+x(4)*p.CornerX);
den=sqrt(ground.^2+p.LowSpeedEpsilon^2);
groundJac=[cs,sn,p.CornerX.*sn-p.CornerY.*cs,zeros(4,4)];
lateralJac=[-sn,cs,p.CornerX.*cs+p.CornerY.*sn,zeros(4,4)];
omegaJac=[zeros(4,3),eye(4)];
kappaJac=(-1./den-d.SlipRatio.*ground./den.^2).*groundJac+ ...
    (p.TireRadius./den).*omegaJac;
alphaJac=(den.*lateralJac-(lateral.*ground./den).*groundJac)./ ...
    (den.^2+lateral.^2);
epsilon=1e-5;fz=max(0,d.NormalLoad);
[fxK,fyK]=evaluateTireMF62(d.SlipRatio+epsilon,d.SlipAngle,d.Camber,fz, ...
    p.RoadGrip,p.RoadMu,p.TireProfile);
[fxA,fyA]=evaluateTireMF62(d.SlipRatio,d.SlipAngle+epsilon,d.Camber,fz, ...
    p.RoadGrip,p.RoadMu,p.TireProfile);
% Post-peak loss of damping remains in the explicit nonlinear force law.
fxSlope=max(0,(fxK-d.ForceX)/epsilon);
fySlope=min(0,(fyA-d.ForceY)/epsilon);
forceXJac=fxSlope.*kappaJac+((fxA-d.ForceX)/epsilon).*alphaJac;
forceYJac=((fyK-d.ForceY)/epsilon).*kappaJac+fySlope.*alphaJac;
bodyX=cs.*forceXJac-sn.*forceYJac;
bodyY=sn.*forceXJac+cs.*forceYJac;
J=zeros(7,7);
J(1,:)=sum(bodyX,1)/p.Mass+[0,x(4),x(3),zeros(1,4)];
J(2,:)=sum(bodyY,1)/p.Mass+[-x(4),0,-x(5),zeros(1,4)];
J(3,:)=sum(p.CornerX.*bodyY-p.CornerY.*bodyX,1)/p.YawInertia;
brakeSlope=d.Allocation.BrakeTorque*p.TireRadius/p.LowSpeedEpsilon.* ...
    (1-tanh(p.TireRadius*x(23:26)/p.LowSpeedEpsilon).^2);
J(4:7,:)=(-p.TireRadius*forceXJac-brakeSlope.*omegaJac)/p.WheelInertia;
end
