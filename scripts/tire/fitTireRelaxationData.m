function result = fitTireRelaxationData(options)
%FITTIRERELAXATIONDATA Identify lateral rolling-distance response from TTC.
%   Fits complete steer-out events at +/-1 degree; steer-back and 6 degree
%   events are held out to assess response shape. Time gaps are never joined.
%   Longitudinal length is an engineering estimate: measured 43100 lateral
%   length times Ckappa/Calpha, assuming equal longitudinal/lateral carcass
%   stiffness. It is NOT a longitudinal transient measurement. The user has
%   authorized using 43100 R20 data as equivalent to 43075 R20.

arguments
    options.ProjectRoot (1,1) string = string(fileparts(fileparts(fileparts(mfilename('fullpath')))))
    options.SaveResults (1,1) logical = true
end
root = options.ProjectRoot;
ttc = fullfile(root,'data','TireData','TTC','round_9');
corner = fullfile(ttc,'RunData_Cornering_Matlab_SI_Round9');
drive = fullfile(ttc,'RunData_DriveBrake_Matlab_SI_Round9');
target = extractEvents(fullfile(corner,'B2356run2.mat'),"43075");
equivalent = extractEvents(fullfile(corner,'B2356run30.mat'),"43100");
events = [target; equivalent];
loads = [222.411; 667.233; 1112.055];
sigmaY = poolLengths(target,loads);
equivalentY = poolLengths(equivalent,loads);
cornerData = load(fullfile(corner,'B2356run31.mat'));
driveData = load(fullfile(drive,'B2356run72.mat'));
cx = zeros(3,1); cy = zeros(3,1);
for k = 1:3
    cx(k) = localStiffness(driveData,loads(k),true);
    cy(k) = localStiffness(cornerData,loads(k),false);
end
sigmaX = equivalentY .* cx ./ cy;
assert(all(isfinite([sigmaX; sigmaY])) && all([sigmaX; sigmaY]>0), ...
    'FSAE:TireRelaxation:InvalidFit','Relaxation lengths must be positive.');
parameters = struct('NormalLoadN',loads,'SigmaXM',sigmaX, ...
    'SigmaYM',sigmaY,'MinimumSpeedMps',0.1, ...
    'TargetTireID',"Hoosier 43075 16x7.5-10 R20, 7 inch rim", ...
    'EquivalentTireID',"Hoosier 43100 18.0x6.0-10 R20, 7 inch rim", ...
    'EquivalentDataApproved',true, ...
    'LateralSource',"TTC Round 9 run 2; +/-1 degree steer-out distance response", ...
    'LongitudinalSource',"43100 runs 30/31/72; equal carcass stiffness estimate", ...
    'LongitudinalIsMeasured',false, ...
    'LateralPressureScope',"Pooled 10/12/14 psi, zero camber, low rolling speed", ...
    'Model',"First-order effective slip, MF62 steady-state forces");
validation = validateEvents(target,loads,sigmaY);
lengths = table(loads,sigmaY,equivalentY,cx,cy,sigmaX, ...
    'VariableNames',{'NormalLoadN','SigmaYM','EquivalentSigmaYM', ...
    'EquivalentCkappaN','EquivalentCalphaNPerRad','SigmaXM'});
result = struct('Parameters',parameters,'Lengths',lengths, ...
    'Events',events,'Validation',validation);
if options.SaveResults
    output = fullfile(root,'data','TireData','relaxation');
    if ~isfolder(output), mkdir(output); end
    save(fullfile(output,'TireRelaxationData.mat'),'result');
    writetable(lengths,fullfile(output,'relaxation_lengths.csv'));
    writetable(events(:,1:14),fullfile(output,'relaxation_events.csv'));
    writetable(validation,fullfile(output,'relaxation_validation.csv'));
end
disp(lengths);
disp(groupsummary(validation,'Partition','median',{'ShapeNRMSE','DistanceFitR2'}));
end

function events = extractEvents(file,tire)
d = load(file);
t = d.ET(:); v = d.V(:)/3.6; sa = d.SA(:);
assert(numel(t)==numel(v) && all(isfinite(t)) && all(diff(t)>=0), ...
    'FSAE:TireRelaxation:Time','Invalid TTC time channel.');
breaks = [1;find(diff(t)>0.05 | diff(t)<=0)+1;numel(t)+1];
events = table;
for b = 1:numel(breaks)-1
    block = (breaks(b):breaks(b+1)-1)';
    if numel(block)<1000 || max(v(block))>2 || range(sa(block))<0.5
        continue
    end
    rolling = v(block)>0.15;
    starts = find(diff([false;rolling])==1);
    ends = find(diff([rolling;false])==-1);
    for e = 1:numel(starts)
        s = block(starts(e)); z = block(ends(e));
        if t(s)-t(block(1))<3 || t(z)-t(s)<1.5, continue; end
        pre = find(t>=t(s)-0.3 & t<t(s)-0.05);
        pre = pre(pre>=block(1));
        if numel(pre)<10, continue; end
        idx = (pre(1):z)';
        tail = idx(t(idx)>t(z)-0.6);
        finalAngle = median(sa(tail));
        initialAngle = median(sa(pre));
        if abs(finalAngle-initialAngle)>0.15, continue; end
        fz = -d.FZ(idx);
        if min(fz)<50, continue; end
        mu = d.FY(idx)./fz;
        distance = cumtrapz(t(idx),max(v(idx),0));
        before = t(idx)<t(s)-0.05;
        after = t(idx)>t(z)-0.6;
        initial = median(mu(before)); final = median(mu(after));
        amplitude = final-initial;
        if abs(amplitude)<0.03, continue; end
        normalized = (mu-initial)/amplitude;
        % Delay sensitivity is retained in the event audit (0/10/20 ms).
        candidates = logspace(log10(0.01),log10(2.0),180);
        errors = zeros(numel(candidates),3);
        for lag = 0:2
            delayed = interp1(t(idx),distance,t(idx)-lag*0.01,'linear',0);
            prediction = 1-exp(-max(delayed,0)./candidates);
            errors(:,lag+1) = mean((normalized-prediction).^2,1)';
        end
        [best,bestIndex] = min(errors,[],'all','linear');
        [lengthIndex,delayIndex] = ind2sub(size(errors),bestIndex);
        sigma = candidates(lengthIndex);
        boundHit = lengthIndex==1 || lengthIndex==numel(candidates);
        r2 = 1-best/max(var(normalized,1),eps);
        partition = "Validation";
        if abs(finalAngle)>0.5 && abs(finalAngle)<1.5
            partition = "Estimation";
        end
        row = table(tire,string(file),b,t(s),t(z),median(fz), ...
            median(d.P(idx)),finalAngle,sigma,(delayIndex-1)*0.01, ...
            sqrt(best),r2,boundHit,partition, ...
            {distance},{normalized}, ...
            'VariableNames',{'Tire','SourceFile','Cycle','StartS','EndS', ...
            'NormalLoadN','PressureKPa','FinalAngleDeg','SigmaM', ...
            'DelayS','ShapeNRMSE','DistanceFitR2','BoundHit','Partition', ...
            'DistanceM','NormalizedForce'});
        events = [events;row]; %#ok<AGROW>
    end
end
assert(height(events)>=20,'FSAE:TireRelaxation:Events', ...
    'Too few complete transient events in %s.',file);
end

function sigma = poolLengths(events,loads)
sigma = zeros(size(loads));
for k = 1:numel(loads)
    mask = events.Partition=="Estimation" & ...
        abs(events.NormalLoadN-loads(k))<120 & ...
        ~events.BoundHit & events.DistanceFitR2>0.5;
    assert(nnz(mask)>=2,'FSAE:TireRelaxation:LoadCoverage', ...
        'Insufficient usable +/-1 degree events near %.0f N.',loads(k));
    sigma(k) = median(events.SigmaM(mask));
end
end

function stiffness = localStiffness(d,loadN,longitudinal)
mask = abs(-d.FZ(:)-loadN)<90 & abs(d.IA(:))<0.1 & ...
    abs(d.P(:)-82.7)<4 & d.V(:)>35 & d.V(:)<45;
if longitudinal
    x = d.SL(:); y = d.FX(:);
    mask = mask & abs(d.SA(:))<0.1 & abs(x)<0.025;
else
    x = deg2rad(d.SA(:)); y = -d.FY(:);
    mask = mask & abs(x)<deg2rad(1.5);
end
assert(nnz(mask)>30,'FSAE:TireRelaxation:StiffnessData', ...
    'Insufficient equivalent-tire stiffness data near %.0f N.',loadN);
coefficient = polyfit(x(mask),y(mask),1);
stiffness = coefficient(1);
assert(isfinite(stiffness) && stiffness>0, ...
    'FSAE:TireRelaxation:Stiffness','Invalid equivalent tire stiffness.');
end

function validation = validateEvents(events,loads,sigma)
validation = events(:,1:14);
for k = 1:height(events)
    lengthM = interp1(loads,sigma, ...
        min(max(events.NormalLoadN(k),loads(1)),loads(end)));
    prediction = 1-exp(-events.DistanceM{k}/lengthM);
    error = events.NormalizedForce{k}-prediction;
    validation.SigmaM(k) = lengthM;
    validation.DelayS(k) = 0;
    validation.ShapeNRMSE(k) = sqrt(mean(error.^2));
    validation.DistanceFitR2(k) = ...
        1-mean(error.^2)/max(var(events.NormalizedForce{k},1),eps);
end
end
