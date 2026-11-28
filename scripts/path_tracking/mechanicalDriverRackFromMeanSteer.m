function rack=mechanicalDriverRackFromMeanSteer(angle,p)
%MECHANICALDRIVERRACKFROMMEANSTEER Invert the sensor's two-front-wheel mean.
%#codegen
lower=-0.8;upper=0.8;
if p.SteeringTable(1,5)>0.5
    lower=p.SteeringTable(1,1);upper=p.SteeringTable(end,1);
end
for iteration=1:24
    middle=(lower+upper)/2;
    wheels=fsaeWheelSteerAngles(middle,p.Wheelbase,p.TrackFront,p.AckermannRate,p.SteeringTable);
    if mean(wheels(1:2))<angle,lower=middle;else,upper=middle;end
end
rack=(lower+upper)/2;
end
