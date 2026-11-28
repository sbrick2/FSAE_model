function config=createMechanicalActuatorDriverConfig(driver,parameters,environment,sampleDistance,plan,options)
%CREATEMECHANICALACTUATORDRIVERCONFIG Fixed-size interface for direct actuation.
arguments
    driver (1,1) struct
    parameters (1,1) struct
    environment (1,1) struct
    sampleDistance (1,1) double {mustBePositive}
    plan (1,1) struct
    options.RequireAccepted (1,1) logical = true
end
assert(~options.RequireAccepted || plan.Accepted,'FSAE:MechanicalDriver:UnacceptedPlan', ...
    'The production driver requires an accepted minimum-time plan.');
assert(size(plan.State,1)==22 && size(plan.Control,1)==6, ...
    'FSAE:MechanicalDriver:PlanDimensions','Expected 22 states and six actuator controls.');
config=createAdaptiveDriverConfig(driver,parameters,environment,sampleDistance);
config.Prediction=configureMechanicalActuatorPrediction(parameters,environment,driver);
config.MaximumSteeringAngle=config.Prediction.MaximumSteeringAngle;
config.PlanAccepted=logical(plan.Accepted);
config.Plan=struct('Station',plan.Station(:),'State',plan.State, ...
    'Control',[plan.Control,plan.Control(:,end)],'Length',plan.Station(end));
config.OptimizationTicks=max(1,round(config.Prediction.OptimizationSampleTime/config.ControlSampleTime));
config.Prediction.OptimizationSampleTime=config.OptimizationTicks*config.ControlSampleTime;
pressure=parameters.Brake.MaxPressure;
if isa(pressure,'Simulink.Parameter') || (isstruct(pressure) && isfield(pressure,'Value'))
    pressure=pressure.Value;
end
config.MaximumBrakePressure=double(pressure);
end
