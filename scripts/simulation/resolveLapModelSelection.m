function [selection,driverModel] = resolveLapModelSelection(cfg)
%RESOLVELAPMODELSELECTION Select model references without running a planner.
arguments
    cfg (1,1) struct
end
selection = resolveVehicleDynamicsModel(cfg.Vehicle.DynamicsModel);
driverModel = "reference_speed";
if isfield(cfg.Driver,"Model")
    driverModel = lower(string(cfg.Driver.Model));
end
if isfield(cfg,'Track') && lower(string(cfg.Track.Name)) == "braking"
    driverModel = "braking_test";
    selection.TopModel = "FSAE_Braking_" + selection.Name;
    selection.DriverModel = "BrakingTestDriverModel";
    selection.ControllerModel = "MechanicalControlVehicleController";
elseif driverModel == "ltv_mpc"
    selection.TopModel = "FSAE_LTVMPC_" + selection.Name;
    selection.DriverModel = "LTVMPCPathTrackingDriver";
    selection.ControllerModel = "MechanicalControlVehicleController";
elseif driverModel == "adaptive_autocross"
    selection.TopModel = "FSAE_AdaptiveAutocross_" + selection.Name;
    selection.DriverModel = "AdaptiveAutocrossDriver";
    selection.ControllerModel = "MechanicalControlVehicleController";
elseif driverModel == "reference_speed"
    selection.DriverModel = "TorqueVectoringPathTrackingDriver";
    selection.ControllerModel = "TorqueVectoringVehicleController";
else
    error("FSAE:Lap:InvalidDriverModel","Unknown driver model: %s",driverModel);
end
end
