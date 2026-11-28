function installMechanicalDriverBuses(projectRoot)
%INSTALLMECHANICALDRIVERBUSES Targeted schema update, preserving vehicle data.
arguments
    projectRoot (1,1) string = string(fileparts(fileparts(fileparts(mfilename('fullpath')))))
end
dictionary=Simulink.data.dictionary.open(fullfile(projectRoot,'data','VehicleData.sldd'));
cleanup=onCleanup(@() close(dictionary));
section=getSection(dictionary,'Design Data');
buses=createMechanicalDriverBusDefinitions(getValue(getEntry(section,'DriverCommandBus')), ...
    getValue(getEntry(section,'DriverDebugBus')));
names=fieldnames(buses);
for j=1:numel(names),upsert(section,names{j},buses.(names{j}));end
saveChanges(dictionary);
for j=1:numel(names)
    value=Simulink.Bus.createMATLABStruct(names{j},[],1,dictionary);
    upsert(section,['Default',names{j}],value);
end
saveChanges(dictionary);
end

function upsert(section,name,value)
if exist(section,name)
    setValue(getEntry(section,name),value);
else
    addEntry(section,name,value);
end
end
