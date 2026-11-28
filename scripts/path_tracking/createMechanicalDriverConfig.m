function config = createMechanicalDriverConfig(driver,parameters,environment,sampleDistance,plan,options)
%CREATEMECHANICALDRIVERCONFIG Numeric production interface for nonlinear driving.
arguments
    driver (1,1) struct
    parameters (1,1) struct
    environment (1,1) struct
    sampleDistance (1,1) double {mustBePositive}
    plan (1,1) struct
    options.RequireAccepted (1,1) logical = true
end
assert(~options.RequireAccepted || plan.Accepted,'FSAE:MechanicalDriver:UnacceptedPlan', ...
    'The production driver requires a feasible accepted minimum-time plan.');
config=createAdaptiveDriverConfig(driver,parameters,environment,sampleDistance);
config.Prediction=configureMechanicalDriverPrediction(parameters,environment,driver);
config.MaximumSteeringAngle=config.Prediction.MaximumSteeringAngle;
config.PlanAccepted=logical(plan.Accepted);
config.Plan=struct('Station',plan.Station(:),'State',plan.State, ...
    'Control',[plan.Control,plan.Control(:,end)],'Length',plan.Station(end));
config.OptimizationTicks=max(1,round(config.Prediction.OptimizationSampleTime/config.ControlSampleTime));
config.Prediction.OptimizationSampleTime=config.OptimizationTicks*config.ControlSampleTime;
end
