function report = runTireRelaxationVerification()
%RUNTIRERELAXATIONVERIFICATION Simulate the authored models and assert behavior.
%   The transient response is checked against the closed-form solution of
%   the first-order ODE, not another numerical implementation of the model.
root = string(fileparts(fileparts(fileparts(mfilename('fullpath')))));
loaded = load(fullfile(root,'data','TireData','relaxation','TireRelaxationData.mat'),'result');
p = loaded.result.Parameters;
profile = getSelectedTireProfile();
normal = [222.411;667.233;1112.055;500];
kappa = [0.02;0.03;-0.01;0.015];
alpha = [0.01;-0.01;0.015;-0.015];
t = (0:0.001:1)';
u = cell(1,7);
u{1} = (t>=0.1).*kappa'; u{2} = (t>=0.1).*alpha';
u{3} = zeros(numel(t),4); u{4} = repmat(normal',numel(t),1);
u{5} = ones(numel(t),4); u{6} = 50*ones(numel(t),4);
u{7} = 10*ones(numel(t),4);
[actual,actualTime] = simulateComponent('TireMF62Relaxation',t,u);
sx = interp1(p.NormalLoadN,p.SigmaXM,normal);
sy = interp1(p.NormalLoadN,p.SigmaYM,normal);
expected = zeros(numel(actualTime),16);
for k = 1:numel(actualTime)
    elapsed = max(actualTime(k)-0.1,0);
    kEff = kappa.*(1-exp(-10*elapsed./sx));
    aEff = alpha.*(1-exp(-10*elapsed./sy));
    [fx,fy,util,scale] = evaluateTireMF62(kEff,aEff,zeros(4,1), ...
        normal,ones(4,1),50*ones(4,1),profile);
    expected(k,:) = [fx;fy;util;scale]';
end
maxForceError = max(abs(actual(:,1:8)-expected(:,1:8)),[],'all');
assert(maxForceError<0.1,'FSAE:TireRelaxation:AnalyticResponse', ...
    'Closed-form step response differs by %.6g N.',maxForceError);
assert(max(abs(actual(:,9:16)-expected(:,9:16)),[],'all')<1e-3, ...
    'FSAE:TireRelaxation:Diagnostics','Incorrect utilization/saturation.');
assert(max(abs(actual(end,1:8)-expected(end,1:8)))<0.01, ...
    'FSAE:TireRelaxation:SteadyState','Steady state does not match MF62.');

reverse = u; reverse{7} = -u{7};
[reverseOutput,reverseTime] = simulateComponent('TireMF62Relaxation',t,reverse);
assert(isequal(actualTime,reverseTime) && ...
    max(abs(actual-reverseOutput),[],'all')<1e-6, ...
    'FSAE:TireRelaxation:Reverse','Reverse transport must use speed magnitude.');

zero = u; zero{7}(:) = 0;
zeroOutput = simulateComponent('TireMF62Relaxation',t,zero);
assert(all(isfinite(zeroOutput),'all'), ...
    'FSAE:TireRelaxation:Standstill','Nonfinite standstill output.');

unloaded = u; unloaded{4}(t>=0.4,:) = 0;
[unloadedOutput,unloadedTime] = simulateComponent('TireMF62Relaxation',t,unloaded);
assert(max(abs(unloadedOutput(unloadedTime>0.4001,1:8)),[],'all')<1e-9, ...
    'FSAE:TireRelaxation:Unload','Unloaded tire must generate zero force.');

road = u; road{6}(t>=0.4,:) = 0.3;
[roadOutput,roadTime] = simulateComponent('TireMF62Relaxation',t,road);
magnitude = hypot(roadOutput(:,1:4),roadOutput(:,5:8));
assert(all(magnitude(roadTime>0.4001,:)<=0.3*normal'+1e-6,'all'), ...
    'FSAE:TireRelaxation:RoadLimit','Road friction cap was exceeded.');

repeat = simulateComponent('TireMF62Relaxation',t,u);
assert(max(abs(repeat-actual),[],'all')<1e-6, ...
    'FSAE:TireRelaxation:Reset','States leaked between simulation runs.');

variant = simulateComponent('TireModel',t,u,3);
assert(max(abs(variant-actual),[],'all')<1e-6, ...
    'FSAE:TireRelaxation:Variant','Mode 3 does not use the relaxation model.');
steady = simulateComponent('TireModel',t,u,1);
baseline = simulateComponent('TireMF62',t,u(1:6));
assert(max(abs(steady-baseline),[],'all')<1e-6, ...
    'FSAE:TireRelaxation:Legacy','Mode 1 steady-state behavior changed.');
pure = u; pure{1}(:) = 0;
for mode = [0 2]
    output = simulateComponent('TireModel',t,pure,mode);
    assert(all(isfinite(output),'all'), ...
        'FSAE:TireRelaxation:LegacyCompile','Legacy variant failed.');
end
report = struct('Passed',true,'Checks',11,'MaxForceErrorN',maxForceError, ...
    'ValidationMedianShapeNRMSE',median(loaded.result.Validation.ShapeNRMSE( ...
    loaded.result.Validation.Partition=="Validation")));
outputFolder = fullfile(root,'results','tire','relaxation');
if ~isfolder(outputFolder),mkdir(outputFolder);end
save(fullfile(outputFolder,'verification.mat'),'report');
disp(report);
end

function [output,time] = simulateComponent(model,t,u,mode)
dataset = Simulink.SimulationData.Dataset;
for k = 1:numel(u)
    signal = timeseries(u{k},t);
    signal = setinterpmethod(signal,'zoh');
    dataset = dataset.addElement(signal);
end
in = Simulink.SimulationInput(model);
in = in.setExternalInput(dataset);
% Root Inport interpolation otherwise turns the sampled step into a ramp.
switch model
    case 'TireModel'
        inputIDs = [1 2 3 4 5 63 82];
    case 'TireMF62'
        inputIDs = [1 2 3 4 5 13];
    otherwise
        inputIDs = 1:7;
end
for sid = inputIDs
    path = Simulink.ID.getFullName(sprintf('%s:%d',model,sid));
    in = in.setBlockParameter(path,'Interpolate','off');
end
in = in.setModelParameter('StopTime',string(t(end)), ...
    'ReturnWorkspaceOutputs','on','SaveOutput','on','SaveTime','on', ...
    'SaveFormat','Dataset','RelTol','1e-7','AbsTol','1e-9', ...
    'OutputOption','SpecifiedOutputTimes','OutputTimes','[0:0.001:1]');
if nargin>=4
    in = in.setVariable('TireSelection',struct('ModelMode',uint8(mode)));
end
result = sim(in);
time = result.yout{1}.Values.Time;
output = zeros(numel(time),16);
for k = 1:4
    values = result.yout{k}.Values;
    if values.IsTimeFirst
        data = reshape(values.Data,numel(time),4);
    else
        data = reshape(values.Data,4,numel(time))';
    end
    output(:,(1:4)+4*(k-1)) = data;
end
end
