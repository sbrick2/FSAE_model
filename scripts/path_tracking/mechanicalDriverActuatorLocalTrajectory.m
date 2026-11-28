function t = mechanicalDriverActuatorLocalTrajectory(track,station,speed,config)
%MECHANICALDRIVERLOCALTRAJECTORY Global guide in the physical station coordinate.
% The guide supplies path, sideslip, yaw rate and a speed envelope. Tracking
% is a cost; the online optimizer also checks the speed at every node.
%#codegen
spacing=max(0.25,max(20,2*max(speed,0))/127);
t=struct('Spacing',spacing,'Curvature',zeros(128,1),'Heading',zeros(128,1), ...
    'Offset',zeros(128,1),'HeadingOffset',zeros(128,1),'Speed',zeros(128,1), ...
    'LeftWidth',zeros(128,1),'RightWidth',zeros(128,1),'Control',zeros(6,128), ...
    'YawRate',zeros(128,1),'Sideslip',zeros(128,1));
n=double(track.SampleCount); ds=double(track.SampleDistance);
for j=1:128
    s=station+(j-1)*spacing;
    coordinate=s/max(ds,1e-6);
    if track.IsClosed
        coordinate=mod(coordinate,n);
    else
        coordinate=min(n-1,max(0,coordinate));
    end
    lower=floor(coordinate)+1; fraction=coordinate-floor(coordinate);
    upper=min(n,lower+1);
    if track.IsClosed,upper=mod(lower,n)+1;end
    t.Curvature(j)=blend(track.Curvature(lower),track.Curvature(upper),fraction);
    difference=atan2(sin(track.Heading(upper)-track.Heading(lower)), ...
        cos(track.Heading(upper)-track.Heading(lower)));
    t.Heading(j)=track.Heading(lower)+fraction*difference;
    if j>1
        change=t.Heading(j)-t.Heading(j-1);
        t.Heading(j)=t.Heading(j-1)+atan2(sin(change),cos(change));
    end
    t.LeftWidth(j)=blend(track.LeftHalfWidth(lower),track.LeftHalfWidth(upper),fraction);
    t.RightWidth(j)=blend(track.RightHalfWidth(lower),track.RightHalfWidth(upper),fraction);
    guideStation=min(config.Plan.Length,max(0,s));
    guide=interp1(config.Plan.Station,config.Plan.State.',guideStation,'linear').';
    t.Offset(j)=guide(1);t.HeadingOffset(j)=guide(2);
    t.YawRate(j)=guide(4);t.Sideslip(j)=guide(3)/max(guide(5),1);
    % Interpolate kinetic energy in station, including a standing start.
    % Linear v(s) would create an artificial low-speed barrier at s=0.
    t.Speed(j)=sqrt(max(0,interp1(config.Plan.Station, ...
        config.Plan.State(5,:).'.^2,guideStation,'linear')));
    t.Control(:,j)=interp1(config.Plan.Station,config.Plan.Control.',guideStation,'linear').';
end
end

function v=blend(a,b,f)
v=a+f*(b-a);
end

