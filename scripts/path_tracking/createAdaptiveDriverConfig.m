function config = createAdaptiveDriverConfig(driver, parameters, environment, sampleDistance)
%CREATEADAPTIVEDRIVERCONFIG One configuration for offline and model execution.
p = createAdaptiveDriverPredictionConfig(parameters,environment);
config = driver;
config = resolveDriverControlSwitches(config);
config.Prediction=p;
config.ControlSampleTime=0.01;
config.Wheelbase=p.Wheelbase;
config.CGToFrontAxle=p.FrontDistance;
config.CGToRearAxle=p.RearDistance;
config.FrontHalfEnvelope=0.5*(p.TrackFront+driver.TireSectionWidth);
config.RearHalfEnvelope=0.5*(p.TrackRear+driver.TireSectionWidth);
config.ProjectionSearchWindow=max(5,ceil(driver.ProjectionSearchDistance/sampleDistance));
config.CurvatureFilterHalfWindow=resolveAdaptiveCurvatureHalfWindow( ...
    driver.SpeedPreviewStep,driver.CurvatureFilterHalfWindow,sampleDistance);
config.SteeringWheelRatio=1;
config.BrakePressurePerAcceleration=1e4;
% Keep the System block parameter entirely numeric/logical for code generation.
config=rmfield(config,'Model');
% LTV-only tuning is not part of the nonlinear driver's compiled parameter.
if isfield(config,'LTVMPC'),config=rmfield(config,'LTVMPC');end
end
