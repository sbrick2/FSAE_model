function analysis = suspensionAckermannMetrics(left_deg,right_deg,wheelbase_mm,track_mm)
%SUSPENSIONACKERMANNMETRICS Ackermann percentage from toe-corrected wheel angles.
% Positive steering is left. 100% means ideal rolling geometry; 0% parallel.
% The equivalent model fit follows fsaeWheelSteerAngles' parallel-to-ideal blend.
arguments
    left_deg (:,1) double {mustBeReal}
    right_deg (:,1) double {mustBeReal}
    wheelbase_mm (1,1) double {mustBeReal,mustBeFinite,mustBePositive}
    track_mm (1,1) double {mustBeReal,mustBeFinite,mustBePositive}
end
assert(numel(left_deg)==numel(right_deg),'SuspensionGeometry:SteeringSize', ...
    '左右前轮转角采样数需要相同。');
left = deg2rad(left_deg); right = deg2rad(right_deg);
count = numel(left);
finite = isfinite(left) & isfinite(right) & abs(left)<pi/2 & abs(right)<pi/2;
turnLeft = left+right>=0;
inner = abs(right); outer = abs(left);
inner(turnLeft) = abs(left(turnLeft)); outer(turnLeft) = abs(right(turnLeft));
equivalent = nan(count,1); idealLeft = equivalent; idealRight = equivalent;
straight = finite & abs(left)<1e-10 & abs(right)<1e-10;
sameTurn = finite & left.*right>0;
equivalent(straight) = 0; idealLeft(straight) = 0; idealRight(straight) = 0;
% Mean cotangent corresponds to the centerline radius for an ideal pair.
tanEquivalent = 2*tan(left(sameTurn)).*tan(right(sameTurn))./ ...
    (tan(left(sameTurn))+tan(right(sameTurn)));
equivalent(sameTurn) = atan(tanEquivalent);
idealLeft(sameTurn) = atan2(tanEquivalent,1-0.5*track_mm/wheelbase_mm*tanEquivalent);
idealRight(sameTurn) = atan2(tanEquivalent,1+0.5*track_mm/wheelbase_mm*tanEquivalent);
idealOuter = atan2(tan(inner),1+track_mm/wheelbase_mm*tan(inner));
idealOuter(~finite) = NaN;
rateValid = sameTurn & min(abs(left),abs(right))>=deg2rad(0.5);
percentage = nan(count,1);
percentage(rateValid) = 100*wheelbase_mm/track_mm* ...
    (1./tan(outer(rateValid))-1./tan(inner(rateValid)));
blend = [idealLeft-equivalent idealRight-equivalent];
deviation = [left-equivalent right-equivalent];
denominator = sum(blend.^2,2);
rateValid = rateValid & denominator>eps;
percentage(~rateValid) = NaN;
modelRate = nan(count,1);
modelRate(rateValid) = sum(blend(rateValid,:).*deviation(rateValid,:),2)./denominator(rateValid);
fit = struct('RateUnclamped',NaN,'Rate',NaN,'RMS_deg',NaN,'SampleCount',nnz(rateValid));
if any(rateValid)
    raw = sum(blend(rateValid,:).*deviation(rateValid,:),'all')/sum(denominator(rateValid));
    fit.RateUnclamped = raw; fit.Rate = min(1,max(0,raw));
    prediction = equivalent+fit.Rate*blend;
    fit.RMS_deg = rad2deg(sqrt(mean((prediction(rateValid,:)- ...
        [left(rateValid) right(rateValid)]).^2,'all')));
end
curves = table(left_deg,right_deg,rad2deg(inner),rad2deg(outer),rad2deg(idealOuter), ...
    percentage,rad2deg(equivalent),rad2deg(idealLeft),rad2deg(idealRight), ...
    rad2deg(left-idealLeft),rad2deg(right-idealRight),modelRate,rateValid, ...
    VariableNames={'SteerFL_deg','SteerFR_deg','InnerSteer_deg','OuterSteer_deg', ...
    'IdealOuterFromInner_deg','AckermannPercent','EquivalentBicycle_deg', ...
    'IdealFL_deg','IdealFR_deg','ErrorFL_deg','ErrorFR_deg','ModelAckermannRate','RateValid'});
analysis = struct('Curves',curves,'ModelFit',fit,'MinimumRateAngle_deg',0.5);
end
