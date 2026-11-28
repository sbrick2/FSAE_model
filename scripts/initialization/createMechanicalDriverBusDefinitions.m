function buses = createMechanicalDriverBusDefinitions(command,debug)
%CREATEMECHANICALDRIVERBUSDEFINITIONS Extend only the nonlinear-driver interface.
buses=struct('MechanicalDriverCommandBus',command,'MechanicalDriverDebugBus',debug);
buses.MechanicalDriverCommandBus.Elements=[command.Elements;elements( ...
    ["LongitudinalForceRequest","YawMomentRequest","UseForceRequests"], ...
    ["double","double","boolean"],["N","N*m","1"])];
actuator=elements(["MotorTorqueTargets","HydraulicBrakeFractionRequest","UseActuatorRequests"], ...
    ["double","double","boolean"],["N*m","1","1"]);
actuator(1).Dimensions=4;
buses.MechanicalDriverCommandBus.Elements=[buses.MechanicalDriverCommandBus.Elements;actuator];
buses.MechanicalDriverDebugBus.Elements=[debug.Elements;elements( ...
    ["PredictionFeasible","ConstraintViolation","SolverExitFlag","SQPIterations", ...
    "FallbackActive","OptimizationUpdated"], ...
    ["boolean","double","double","double","boolean","boolean"],repmat("1",1,6))];
end

function e=elements(names,types,units)
e=repmat(Simulink.BusElement,numel(names),1);
for j=1:numel(names)
    e(j).Name=char(names(j));e(j).DataType=char(types(j));e(j).Unit=char(units(j));
end
end
