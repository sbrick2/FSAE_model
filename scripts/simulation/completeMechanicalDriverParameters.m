function parameters = completeMechanicalDriverParameters(parameters,projectRoot)
%COMPLETEMECHANICALDRIVERPARAMETERS Read installed body dynamics even for 7DOF.
% This supplies the predictor, without changing the selected vehicle plant.
if ~isfield(parameters,'Vehicle10DOFSuspension')
    dictionary=Simulink.data.dictionary.open(fullfile(projectRoot,'data','VehicleData.sldd'));
    cleanup=onCleanup(@() close(dictionary));
    parameters.Vehicle10DOFSuspension=getValue(getEntry( ...
        getSection(dictionary,'Design Data'),'Vehicle10DOFSuspension'));
end
end
