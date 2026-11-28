function [fx,fy,capacity,kappa] = mechanicalDriverWheelForces(demand,alpha,gamma,fz,p)
%MECHANICALDRIVERWHEELFORCES Invert the plant tire on the stable slip branch.
% No friction-circle approximation replaces the combined-slip tire model.
% Fx capacity depends on each wheel's load, slip angle, camber and surface.
%#codegen
loads=max(0,fz);
peakSlip=p.MaximumSlip*ones(4,1);
[positive,~]=evaluateTireMF62(peakSlip,alpha,gamma,loads, ...
    p.RoadGrip,p.RoadMu,p.TireProfile);
[negative,~]=evaluateTireMF62(-peakSlip,alpha,gamma,loads, ...
    p.RoadGrip,p.RoadMu,p.TireProfile);
capacity=min(abs(positive),abs(negative));
capacity(loads<=0)=0;
target=min(capacity,max(-capacity,demand));
lower=-peakSlip; upper=peakSlip;
forceLower=negative; forceUpper=positive;
% A bounded inverse avoids accepting requests beyond the pre-peak branch.
for iteration=1:9
    middle=(lower+upper)/2;
    [test,~]=evaluateTireMF62(middle,alpha,gamma,loads, ...
        p.RoadGrip,p.RoadMu,p.TireProfile);
    mask=test<target;
    lower(mask)=middle(mask); upper(~mask)=middle(~mask);
    forceLower(mask)=test(mask); forceUpper(~mask)=test(~mask);
end
kappa=lower+min(1,max(0,(target-forceLower)./ ...
    max(forceUpper-forceLower,1e-9))).*(upper-lower);
[fx,fy]=evaluateTireMF62(kappa,alpha,gamma,loads, ...
    p.RoadGrip,p.RoadMu,p.TireProfile);
% Contact is explicitly lost; the load threshold is never a load floor.
inactive=loads<=0;
fx(inactive)=0; fy(inactive)=0;
end
