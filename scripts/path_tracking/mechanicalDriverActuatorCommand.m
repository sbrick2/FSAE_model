function a=mechanicalDriverActuatorCommand(u,capacity,motorSpeed,previous,soc,dt,p)
%MECHANICALDRIVERACTUATORCOMMAND Explicit motor targets and one brake circuit.
% u = [rack; four motor torque targets; normalized hydraulic pressure].
% Device limits are applied to actual commands, matching the native plant.
% Tire saturation is evaluated by the physical force law and outer planner.
%#codegen
raw=u(2:5);
if isfield(p,'EnableTV') && ~p.EnableTV
    raw(1:2)=mean(raw(1:2));raw(3:4)=mean(raw(3:4));
end
step=p.TorqueRate*max(dt,0);
motor=min(p.MotorTorqueLimit,max(-p.MotorTorqueLimit,raw));
motor=min(previous+step,max(previous-step,motor));
regen=(~isfield(p,'EnableRegen') || p.EnableRegen) && soc<p.SOCUpperLimit;
for j=1:4
    if (~regen && ((motorSpeed(j)>=0 && motor(j)<0) || (motorSpeed(j)<0 && motor(j)>0))) || ...
            (motorSpeed(j)>=p.MotorSpeedLimit && motor(j)>0) || ...
            (motorSpeed(j)<=-p.MotorSpeedLimit && motor(j)<0)
        motor(j)=0;
    end
end
drive=sum(max(motor.*motorSpeed,0))/p.InverterEfficiency;
charge=-sum(min(motor.*motorSpeed,0))*p.InverterEfficiency;
for j=1:4
    if motor(j)*motorSpeed(j)>0 && drive>p.DrivePowerLimit
        motor(j)=motor(j)*p.DrivePowerLimit/max(drive,p.PowerEpsilon);
    elseif motor(j)*motorSpeed(j)<0 && charge>p.RegenPowerLimit
        motor(j)=motor(j)*p.RegenPowerLimit/max(charge,p.PowerEpsilon);
    end
end
brake=p.BrakeMaxTorque*min(1,max(0,u(6)));
force=motor*p.GearProduct/p.TireRadius-brake/p.TireRadius;
power=sum(max(motor.*motorSpeed,0))/p.InverterEfficiency+ ...
    sum(min(motor.*motorSpeed,0))*p.InverterEfficiency;
limited=any(abs(motor-raw)>1e-8) || any(abs(force)>capacity+1);
a=struct('MotorTorque',motor,'BrakeTorque',brake,'RegenTorque',max(0,-motor), ...
    'Power',power,'WheelForce',force,'YawMoment',-p.CornerY.'*force, ...
    'ForceResidual',0,'YawResidual',0,'UnconstrainedTorque',raw, ...
    'RegenActive',any(motor.*motorSpeed<0),'PowerActive',drive>=0.999*p.DrivePowerLimit || ...
    charge>=0.999*p.RegenPowerLimit,'Limited',limited,'ExitFlag',1, ...
    'ConstraintViolation',0);
end

