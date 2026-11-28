function capacity = mechanicalDriverTireCapacity(alpha,gamma,fz,p)
%MECHANICALDRIVERTIRECAPACITY Available longitudinal force before slip cut.
%#codegen
kappa=p.MaximumSlip*ones(4,1);
[positive,~]=evaluateTireMF62(kappa,alpha,gamma,max(0,fz), ...
    p.RoadGrip,p.RoadMu,p.TireProfile);
[negative,~]=evaluateTireMF62(-kappa,alpha,gamma,max(0,fz), ...
    p.RoadGrip,p.RoadMu,p.TireProfile);
capacity=min(abs(positive),abs(negative));
capacity(fz<=0)=0;
end
