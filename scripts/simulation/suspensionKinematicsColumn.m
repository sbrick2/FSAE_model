function values = suspensionKinematicsColumn(vehicle,column)
%SUSPENSIONKINEMATICSCOLUMN Numeric lookup parameters for standard Simulink blocks.
tableData=suspensionKinematicsParameters(vehicle);
values=tableData(:,column);
end
