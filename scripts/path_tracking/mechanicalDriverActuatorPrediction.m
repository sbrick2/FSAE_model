function [next,d] = mechanicalDriverActuatorPrediction(x,u,k,heading,dt,p,steps,road)
%MECHANICALDRIVERPREDICTION Integrate with bounded substeps and rack slew.
% Used for final nonlinear rollout as well as shooting sensitivities.
%#codegen
next=x;
if nargin<7
    integrationStep=p.IntegrationStep;
    if numel(x)==26,integrationStep=min(integrationStep,p.WheelIntegrationStep);end
    steps=max(1,ceil(dt/integrationStep));
end
h=dt/steps;
onTrack=nargin>=8;
for j=1:steps
    rackStep=p.MaximumSteeringRate*h;
    next(18)=min(next(18)+rackStep,max(next(18)-rackStep,u(1)));
    frameHeading=heading+k*(next(6)-x(6));frameCurvature=k;
    if onTrack
        node=mechanicalDriverSampleTrajectory(road,next(6));
        frameHeading=node.Heading;frameCurvature=node.Curvature;
    end
    worldHeading=frameHeading+next(2);yawRate=next(4);
    [dx,d]=mechanicalDriverActuatorDynamics(next,u,frameCurvature,frameHeading,p,h,true);
    % A linearly implicit tire step remains stable at launch without taking
    % tens of thousands of tiny explicit steps. The nonlinear force law is
    % still evaluated at every substep; only its stiff slope is frozen.
    if numel(x)==26
        indices=[5,3,4,23:26];
        stiffJacobian=mechanicalDriverWheelJacobian(next,d,p);
        stiffChange=(eye(7)-h*stiffJacobian)\(h*dx(indices));
        stiffState=next(indices)+stiffChange;
    else
        lateralJacobian=mechanicalDriverLateralJacobian(next,d,p);
        lateralChange=(eye(2)-h*lateralJacobian)\(h*dx(3:4));
        lateralState=next(3:4)+lateralChange;
    end
    % Dynamics uses the interval-average slew ramp. Its endpoint is applied
    % directly by the native powertrain, without another first-order filter.
    targetCommand=d.Allocation.MotorTorque;
    body=mechanicalDriverBodyStep(next(7:12),dx(7:12),h,p);
    next=next+h*dx;
    if numel(x)==26,next(indices)=stiffState;else,next(3:4)=lateralState;end
    next(7:12)=body;
    next(13:16)=targetCommand;
    next(19:22)=targetCommand;
    next(5)=max(0,next(5));
    next(17)=min(1,max(0,next(17)));
    if onTrack
        future=mechanicalDriverSampleTrajectory(road,next(6));
        headingDiff=worldHeading+h*yawRate-future.Heading;
        next(2)=atan2(sin(headingDiff),cos(headingDiff));
    end
end
frameHeading=heading+k*(next(6)-x(6));frameCurvature=k;
if onTrack
    node=mechanicalDriverSampleTrajectory(road,next(6));
    frameHeading=node.Heading;frameCurvature=node.Curvature;
end
[~,d]=mechanicalDriverActuatorDynamics(next,u,frameCurvature,frameHeading,p,h);
end

