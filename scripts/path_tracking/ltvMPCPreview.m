function t=ltvMPCPreview(track,station,speed,config)
%LTVMPCPREVIEW Twelve time nodes sampled from a spatial GGV speed profile.
% Kinetic-energy interpolation avoids the zero-speed standing-start barrier.
%#codegen
t=struct('Speed',zeros(12,1),'Curvature',zeros(12,1), ...
    'LeftWidth',zeros(12,1),'RightWidth',zeros(12,1), ...
    'Acceleration',zeros(12,1),'Distance',zeros(12,1));
n=double(track.SampleCount);ds=track.SampleDistance;
distance=0;previewSpeed=max(2,speed);
for j=1:12
    distance=distance+previewSpeed*config.Options.HorizonStep;
    coordinate=(station+distance)/ds;
    if track.IsClosed && station+distance<config.NumberOfLaps*track.TrackLength-ds
        coordinate=mod(coordinate,n);
    else
        coordinate=min(n-1,max(0,coordinate));
    end
    lo=floor(coordinate)+1;f=coordinate-floor(coordinate);hi=min(n,lo+1);
    if track.IsClosed && station+distance<config.NumberOfLaps*track.TrackLength-ds
        hi=mod(lo,n)+1;
    end
    energy0=track.ReferenceSpeed(lo)^2;energy1=track.ReferenceSpeed(hi)^2;
    target=sqrt(max(0,energy0+f*(energy1-energy0)));
    k=track.Curvature(lo)+f*(track.Curvature(hi)-track.Curvature(lo));
    target=min(target,sqrt(config.Options.MaximumLateralAcceleration/max(abs(k),1e-6)));
    t.Speed(j)=min(config.MaximumSpeed,target);
    t.Curvature(j)=k;t.Distance(j)=distance;
    t.LeftWidth(j)=track.LeftHalfWidth(lo)+f*(track.LeftHalfWidth(hi)-track.LeftHalfWidth(lo));
    t.RightWidth(j)=track.RightHalfWidth(lo)+f*(track.RightHalfWidth(hi)-track.RightHalfWidth(lo));
    t.Acceleration(j)=min(config.MaximumAcceleration,max(-config.PlanningDeceleration, ...
        (energy1-energy0)/(2*ds)));
    previewSpeed=max(2,0.5*(previewSpeed+target));
end
end
