function [index,fraction,px,py,heading,k,left,right] = ...
    mechanicalDriverProjectPose(track,x,y,previous,config)
%MECHANICALDRIVERPROJECTPOSE Local segment projection on the physical track.
%#codegen
n=double(track.SampleCount);
previous=min(n,max(1,floor(previous)));
window=min(config.ProjectionSearchWindow,floor(n/2));
index=previous; fraction=0; px=track.X(previous);py=track.Y(previous);
best=realmax;
for offset=-window:window
    lower=previous+offset;
    if track.IsClosed,lower=mod(lower-1,n)+1;else,lower=min(n-1,max(1,lower));end
    upper=lower+1;
    if track.IsClosed,upper=mod(upper-1,n)+1;end
    dx=track.X(upper)-track.X(lower);dy=track.Y(upper)-track.Y(lower);
    f=min(1,max(0,((x-track.X(lower))*dx+(y-track.Y(lower))*dy)/max(dx^2+dy^2,1e-12)));
    qx=track.X(lower)+f*dx;qy=track.Y(lower)+f*dy;
    distance=(qx-x)^2+(qy-y)^2;
    if distance<best,best=distance;index=lower;fraction=f;px=qx;py=qy;end
end
upper=min(n,index+1);
if track.IsClosed,upper=mod(index,n)+1;end
angle=track.Heading(upper)-track.Heading(index);
angle=atan2(sin(angle),cos(angle));
heading=track.Heading(index)+fraction*angle;
k=track.Curvature(index)+fraction*(track.Curvature(upper)-track.Curvature(index));
left=track.LeftHalfWidth(index)+fraction*(track.LeftHalfWidth(upper)-track.LeftHalfWidth(index));
right=track.RightHalfWidth(index)+fraction*(track.RightHalfWidth(upper)-track.RightHalfWidth(index));
end
