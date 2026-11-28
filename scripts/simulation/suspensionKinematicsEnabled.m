function value = suspensionKinematicsEnabled(vehicle)
%SUSPENSIONKINEMATICSENABLED Scalar gate evaluated at model initialization.
tableData=suspensionKinematicsParameters(vehicle);
value=tableData(1,10);
end
