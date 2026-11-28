function [motor,brake,tc,absActive,limited]=mechanicalDriverSlipProtection( ...
    motor,brake,wheelSpeed,ground,normalLoad,valid,p,enableTC)
%MECHANICALDRIVERSLIPPROTECTION Shared native/predicted TC and common ABS.
% Feedback can cut torque immediately; the requested slew limit remains
% upstream. Hydraulic pressure is reduced uniformly for the fixed circuit.
%#codegen
peripheral=wheelSpeed*p.TireRadius;
slip=(peripheral-ground)./max(p.LowSpeedEpsilon,max(abs(peripheral),abs(ground)));
tc=false;absActive=false;limited=false(4,1);
if enableTC
    for j=1:4
        if valid(j) && motor(j)>0 && slip(j)>p.MaximumSlip
            factor=max(0,min(1,(0.25-slip(j))/(0.25-p.MaximumSlip)));
            motor(j)=motor(j)*factor;tc=true;limited(j)=true;
        end
    end
end
commonFactor=1;
for j=1:4
    if valid(j) && normalLoad(j)>=p.MinimumNormalLoad && slip(j)<-p.MaximumSlip
        factor=max(0,min(1,(0.25+slip(j))/(0.25-p.MaximumSlip)));
        commonFactor=min(commonFactor,factor);absActive=true;
        if motor(j)<0,motor(j)=motor(j)*factor;limited(j)=true;end
    end
end
brake=brake*commonFactor;
end
