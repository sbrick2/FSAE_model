function u=mechanicalDriverActuatorBackupCommand(state,t,p,dt)
%MECHANICALDRIVERACTUATORBACKUPCOMMAND Feedback recovery with physical allocation.
% Re-evaluate from current state when no feasible MPC sequence is available.
% The same law generates prediction backups and high-rate actual requests.
%#codegen
target=mechanicalDriverActuatorSampleTrajectory(t,state(6));
rack=target.Control(1)-0.25*(state(1)-target.Offset)- ...
    0.6*(state(2)-target.HeadingOffset);
rack=min(p.MaximumSteeringAngle,max(-p.MaximumSteeringAngle,rack));
wheelForce=target.Control(2:5)*p.GearProduct/p.TireRadius- ...
    p.BrakeMaxTorque*target.Control(6)/p.TireRadius;
demand=sum(wheelForce)+2*p.Mass*(target.Speed-state(5));
for previewStage=1:16
    ahead=max(t.Spacing,previewStage*max(1,state(5))*p.HorizonStep);
    preview=mechanicalDriverActuatorSampleTrajectory(t,state(6)+ahead);
    acceleration=(preview.Speed^2-state(5)^2)/(2*ahead);
    if acceleration<0
        drag=0.5*p.AirDensity*p.DragArea*state(5)^2;
        demand=min(demand,p.Mass*acceleration+drag);
    end
end
% Preserve rear slip through a sideslip-dependent target yaw rate.
beta=state(3)/max(state(5),1);
referenceYaw=target.YawRate+max(state(5),1)/p.RearDistance*(beta-target.Sideslip);
moment=-p.CornerY.'*wheelForce-2*p.YawInertia*(state(4)-referenceYaw);
[~,d]=mechanicalDriverDynamics(state,[rack;demand;moment], ...
    target.Curvature,target.Heading,p,dt);
if mechanicalDriverUnstableRearContact(d,p)
    % Once rear cornering stiffness is negative, longitudinal tracking must
    % yield to restoring yaw stability. Device/tire constraints still apply.
    recovery=p;recovery.ForceWeight=0;
    [~,d]=mechanicalDriverDynamics(state,[rack;demand;moment], ...
        target.Curvature,target.Heading,recovery,dt);
end
activeBrakes=p.BrakeMaxTorque>1e-9;
if any(activeBrakes)
    brakeFraction=mean(d.Allocation.BrakeTorque(activeBrakes)./p.BrakeMaxTorque(activeBrakes));
else
    brakeFraction=0.0;
end
u=[rack;d.Allocation.MotorTorque;brakeFraction];
end
