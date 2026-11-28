function step = mechanicalDriverPlanningIntegrationStep(state,p)
%MECHANICALDRIVERPLANNINGINTEGRATIONSTEP Resolve stiff low-speed tire/body coupling.
% Hold these interval limits fixed during each NLP solve. Recheck the solved
% speeds before acceptance and refine outside the smooth optimization.
step=p.IntegrationStep*ones(1,size(state,2)-1);
lowSpeed=min(state(5,1:end-1),state(5,2:end))<5;
step(lowSpeed)=min(p.IntegrationStep,p.WheelIntegrationStep);
end
