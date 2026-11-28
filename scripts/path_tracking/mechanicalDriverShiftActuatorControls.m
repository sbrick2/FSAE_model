function shifted=mechanicalDriverShiftActuatorControls(controls,coordinate)
%MECHANICALDRIVERSHIFTACTUATORCONTROLS Shift a warm start by actual elapsed time.
%#codegen
shifted=zeros(6,16);
for j=1:16
    position=min(16,j+coordinate);lower=floor(position);upper=min(16,lower+1);
    shifted(:,j)=controls(:,lower)+(position-lower)*(controls(:,upper)-controls(:,lower));
end
end
