function [A,B] = ltvMPCDiscreteModel(speed,curvature,config)
%LTVMPCDISCRETEMODEL Bicycle model at each horizon node, Tustin discretized.
% x=[path offset; heading error; lateral speed; yaw rate; forward speed].
% u=[mean front steer; net longitudinal acceleration].
%#codegen
p=config.Prediction;
v=max(config.Options.MinimumModelSpeed,speed);
cf=p.FrontStiffness;cr=p.RearStiffness;a=p.FrontDistance;b=p.RearDistance;
Ac=zeros(5);Bc=zeros(5,2);
Ac(1,2)=max(0,speed);Ac(1,3)=1;
Ac(2,4)=1;Ac(2,5)=-curvature;
Ac(3,3)=-(cf+cr)/(p.Mass*v);
Ac(3,4)=-v+(cr*b-cf*a)/(p.Mass*v);
Ac(4,3)=(cr*b-cf*a)/(p.YawInertia*v);
Ac(4,4)=-(cf*a*a+cr*b*b)/(p.YawInertia*v);
Bc(3,1)=cf/p.Mass;Bc(4,1)=cf*a/p.YawInertia;Bc(5,2)=1;
dt=config.Options.HorizonStep;
left=eye(5)-0.5*dt*Ac;
A=left\(eye(5)+0.5*dt*Ac);
B=left\(dt*Bc);
end
