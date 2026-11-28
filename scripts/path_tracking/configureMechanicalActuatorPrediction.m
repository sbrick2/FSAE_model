function p=configureMechanicalActuatorPrediction(parameters,environment,driver)
%CONFIGUREMECHANICALACTUATORPREDICTION Six executable controls with shared physics.
p=configureMechanicalDriverPrediction(parameters,environment,driver);
p.ControlScale=[0.5;p.MotorTorqueLimit*ones(4,1);1];
p.ControlRateWeights=[4;0.15*ones(4,1);0.3];
p.EnableTV=logical(driver.EnableTV);
p.EnableTC=logical(driver.EnableTC);
% Energy is a slow state; scale its defect tightly enough to resolve the
% native regeneration cutoff without permitting artificial energy jumps.
p.StateScale(17)=0.01;
end
