function [c,eq,jc,je] = mechanicalDriverActuatorStage(z,k,h,left,right,p,steps,derivatives)
%MECHANICALDRIVERCOLLOCATIONSTAGE Local multiple-shooting defect and Jacobian.
% z = [x_i(22); x_(i+1)(22); u_i(6); interval(1)]. Fast motor and suspension
% states use the same integration as online prediction. Jacobian rows are
% residuals, columns local variables, for sparse assembly.
%#codegen
x=z(1:22); next=z(23:44); u=z(45:50); dt=z(51);
if nargin<7,steps=max(1,ceil(dt/p.IntegrationStep));end
if nargin<8,derivatives=nargout>2;end
frameCurvature=intervalCurvature(x,next,k,h);
[predicted,~]=mechanicalDriverActuatorPrediction(x,u,frameCurvature,h(1),dt,p,steps);
[~,d]=mechanicalDriverActuatorDynamics(x,u,k(1),h(1),p,dt);
[~,dn]=mechanicalDriverActuatorDynamics(next,u,k(2),h(2),p,dt);
c=inequalities(x,next,u,dt,k,left,right,d,dn,p);
eq=(next-predicted)./p.StateScale;
jc=zeros(28,51); je=zeros(22,51);
if derivatives
    scale=[p.StateScale;p.StateScale;p.ControlScale;0.3];
    for column=1:51
        step=1e-6*max(scale(column),abs(z(column)));
        plus=z; minus=z;
        plus(column)=plus(column)+step; minus(column)=minus(column)-step;
        [cp,ep]=shiftedResidual(plus,column,k,h,left,right,p,steps,d,dn,predicted);
        [cm,em]=shiftedResidual(minus,column,k,h,left,right,p,steps,d,dn,predicted);
        jc(:,column)=(cp-cm)/(2*step);
        je(:,column)=(ep-em)/(2*step);
    end
end
end

function [c,eq]=shiftedResidual(z,column,k,h,left,right,p,steps,d,dn,predicted)
x=z(1:22); next=z(23:44); u=z(45:50); dt=z(51);
if column<=22 || column==28 || column>44
    frameCurvature=intervalCurvature(x,next,k,h);
    [predicted,~]=mechanicalDriverActuatorPrediction(x,u,frameCurvature,h(1),dt,p,steps);
    [~,d]=mechanicalDriverActuatorDynamics(x,u,k(1),h(1),p,dt);
end
if column>22
    [~,dn]=mechanicalDriverActuatorDynamics(next,u,k(2),h(2),p,dt);
end
c=inequalities(x,next,u,dt,k,left,right,d,dn,p);
eq=(next-predicted)./p.StateScale;
end

function value=intervalCurvature(x,next,k,h)
distance=next(6)-x(6);
value=mean(k);
if abs(distance)>1e-6
    dh=atan2(sin(h(2)-h(1)),cos(h(2)-h(1)));
    value=dh/distance;
end
end

function c=inequalities(x,next,u,dt,k,left,right,d,dnext,p)
c1=mechanicalDriverStageConstraints(x,u,k(1),left(1),right(1),d,p);
c2=mechanicalDriverStageConstraints(next,u,k(2),left(2),right(2),dnext,p);
rate=(next(18)-x(18))/p.MaximumSteeringAngle;
allow=p.MaximumSteeringRate*dt/p.MaximumSteeringAngle;
c=[c1;c2;rate-allow;-rate-allow];
end

