function [motor,hydraulicFraction] = mechanicalDriverBrakeBlend(force,motorSpeed,soc,p)
%MECHANICALDRIVERBRAKEBLEND Regeneration first, fixed-circuit friction remainder.
% Targets use the same battery/device limits as the downstream controller;
% that controller applies torque slew and wheel-slip protection afterwards.
%#codegen
brakingForce=max(0,-force);
motor=zeros(4,1);
if p.EnableRegen && isfinite(soc) && all(isfinite(motorSpeed)) && soc<p.SOCUpperLimit
    motor(:)=-min(p.MotorTorqueLimit,brakingForce*p.TireRadius/(4*p.GearProduct));
    motor(motorSpeed<=0)=0;
    charge=-sum(motor.*motorSpeed)*p.InverterEfficiency;
    motor=motor*min(1,p.RegenPowerLimit/max(charge,p.PowerEpsilon));
end
regenForce=-sum(motor)*p.GearProduct/p.TireRadius;
brakeCapacity=sum(max(p.BrakeMaxTorque,0.0));
if brakeCapacity>1.0e-9
    hydraulicFraction=min(1,max(0,brakingForce-regenForce)*p.TireRadius/brakeCapacity);
else
    hydraulicFraction=0.0;
end
end
