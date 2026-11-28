function tableData = createSuspensionAckermannTable(analysis)
%CREATESUSPENSIONACKERMANNTABLE Convert solved linkage angles to vehicle lookup.
% Columns: equivalent bicycle angle rad, FL rad, FR rad, rack m, enabled.
% Keep the continuous valid assembly branch containing the centered rack.
arguments
    analysis (1,1) struct
end
assert(isfield(analysis,'Curves') && istable(analysis.Curves), ...
    'SuspensionGeometry:AckermannFormat','阿克曼结果缺少曲线表。');
curves=analysis.Curves;
names={'RackDisplacement_mm','EquivalentBicycle_deg','SteerFL_deg','SteerFR_deg','Valid'};
assert(all(ismember(names,curves.Properties.VariableNames)), ...
    'SuspensionGeometry:AckermannFormat','阿克曼曲线缺少齿条或左右轮转角。');
rack=curves.RackDisplacement_mm;
assert(isnumeric(rack) && isreal(rack) && all(isfinite(rack)) && all(diff(rack)>0), ...
    'SuspensionGeometry:AckermannRack','阿克曼齿条采样必须为有限、严格递增数值。');
angles=curves{:,{'EquivalentBicycle_deg','SteerFL_deg','SteerFR_deg'}};
assert(isnumeric(angles) && isreal(angles), ...
    'SuspensionGeometry:AckermannAngles','阿克曼转角必须为实数。');
valid=curves.Valid & all(isfinite(angles),2) & all(abs(angles)<90,2);
zero=find(rack==0,1);
assert(~isempty(zero) && valid(zero) && all(abs(angles(zero,:))<1e-8), ...
    'SuspensionGeometry:AckermannCenter','阿克曼曲线必须包含有效的零齿条、零转向增量。');
first=zero; last=zero;
while first>1 && valid(first-1), first=first-1; end
while last<numel(rack) && valid(last+1), last=last+1; end
indices=first:last;
assert(numel(indices)>=3 && first<zero && last>zero, ...
    'SuspensionGeometry:AckermannTravel','零齿条两侧必须都有连续有效的转向采样。');
grid=deg2rad(angles(indices,1));
assert(all(diff(grid)>1e-12) || all(diff(grid)<-1e-12), ...
    'SuspensionGeometry:AckermannMonotonic','有效齿条范围内的等效转角必须严格单调，请缩小扫描范围。');
tableData=[deg2rad(angles(indices,:)),rack(indices)/1000,ones(numel(indices),1)];
if grid(1)>grid(end), tableData=flipud(tableData); end
assert(tableData(1,1)<0 && tableData(end,1)>0 && ...
    all(diff(mean(tableData(:,2:3),2))>0), ...
    'SuspensionGeometry:AckermannMonotonic','左右轮平均转角必须跨过零点并随等效转角递增。');
end
