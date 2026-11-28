function p = configureMechanicalDriverPrediction(parameters,environment,driver)
%CONFIGUREMECHANICALDRIVERPREDICTION Identical physics for planning and control.
p=createMechanicalDriverPredictionConfig(parameters,environment);
driver=resolveDriverControlSwitches(driver);
p.EnableRegen=driver.EnableRegen;
p.MaximumSteeringAngle=driver.MaximumSteeringAngle;
if p.SteeringTable(1,5)>0.5
    p.MaximumSteeringAngle=min(p.MaximumSteeringAngle, ...
        min(-p.SteeringTable(1,1),p.SteeringTable(end,1)));
end
p.MaximumSteeringRate=driver.MaximumSteeringRate;
p.BoundaryReserve=driver.BoundaryReserve;
p.FrontHalfEnvelope=(p.TrackFront+driver.TireSectionWidth)/2;
p.RearHalfEnvelope=(p.TrackRear+driver.TireSectionWidth)/2;
p.OptimizationSampleTime=0.1;
if isfield(driver,'OptimizationSampleTime')
    validateattributes(driver.OptimizationSampleTime,{'double'}, ...
        {'scalar','real','finite','>=',0.01,'<=',0.2});
    p.OptimizationSampleTime=driver.OptimizationSampleTime;
end
end
