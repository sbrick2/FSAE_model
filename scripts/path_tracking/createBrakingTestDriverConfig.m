function config = createBrakingTestDriverConfig(parameters, environment, driver, braking)
%CREATEBRAKINGTESTDRIVERCONFIG Bind the speed trigger to actual actuator limits.
root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
driver = resolveDriverControlSwitches(driver);
parameters = completeMechanicalDriverParameters(parameters,root);
prediction = configureMechanicalActuatorPrediction(parameters,environment,driver);
prediction.EnableTV = false;
pressure = parameters.Brake.MaxPressure;
if isa(pressure,'Simulink.Parameter') || (isstruct(pressure) && isfield(pressure,'Value'))
    pressure = pressure.Value;
end
config = struct('Prediction',prediction,'ControlSampleTime',0.01, ...
    'TargetSpeed',braking.TargetSpeed,'StandstillSpeed',braking.StandstillSpeed, ...
    'StandstillHoldTime',braking.StandstillHoldTime, ...
    'MaximumBrakePressure',double(pressure),'EnableTC',logical(driver.EnableTC), ...
    'EnableRegen',driver.EnableRegen);
end
