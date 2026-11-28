function s=mechanicalDriverShootingNodes(track,maximumDistance,laps)
%MECHANICALDRIVERSHOOTINGNODES Spatial mesh for planning and reusable seeds.
source=(0:numel(track.X)-1)*track.SampleDistance;
s=0;total=track.Length*laps;
while s(end)<total
    local=mod(s(end),track.Length);
    first=max(1,min(numel(source),floor(local/track.SampleDistance)+1));
    last=min(numel(source),first+ceil(maximumDistance/track.SampleDistance));
    peakCurvature=max(abs(track.Curvature(first:last)));
    guideSpeed=max(1,track.ReferenceSpeed(first));
    distance=min([maximumDistance,0.15/max(peakCurvature,0.01),max(0.5,0.35*guideSpeed)]);
    if s(end)<5,distance=min(distance,1);end
    s(end+1)=min(total,s(end)+max(0.2,distance)); %#ok<AGROW>
end
if numel(s)<3,s=[0,total/2,total];end
end
