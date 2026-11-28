function gate = resolveLapFinishGate(track)
%RESOLVELAPFINISHGATE Physical finish line for open and closed track samples.
% Closed tracks often omit the duplicate endpoint. Their finish is the start
% point after the closing segment, rather than the last sampled point.
arguments
    track (1,1) struct
end
gate=struct('Valid',false,'Point',[NaN,NaN],'Tangent',[NaN,NaN], ...
    'Normal',[NaN,NaN],'HalfWidth',NaN);
required=["X","Y","LeftHalfWidth","RightHalfWidth"];
if ~all(isfield(track,required)) || numel(track.X)<2 || numel(track.Y)~=numel(track.X)
    return
end
index=numel(track.X);previous=index-1;
pointTolerance=100*eps(max([1;abs(double(track.X(:)));abs(double(track.Y(:)))]));
if isfield(track,'IsClosed') && track.IsClosed
    index=1;previous=numel(track.X);
    if hypot(track.X(1)-track.X(end),track.Y(1)-track.Y(end))<=pointTolerance
        previous=previous-1;
    end
end
point=[double(track.X(index)),double(track.Y(index))];
tangent=point-[double(track.X(previous)),double(track.Y(previous))];
tangentLength=hypot(tangent(1),tangent(2));
if tangentLength<=pointTolerance || ~all(isfinite([point,tangent])) || ...
        isempty(track.LeftHalfWidth) || isempty(track.RightHalfWidth)
    return
end
halfWidth=max(double(track.LeftHalfWidth(min(index,end))), ...
    double(track.RightHalfWidth(min(index,end))));
if ~isfinite(halfWidth) || halfWidth<=0,return;end
gate.Valid=true;gate.Point=point;gate.Tangent=tangent/tangentLength;
gate.Normal=[-gate.Tangent(2),gate.Tangent(1)];gate.HalfWidth=halfWidth;
end
