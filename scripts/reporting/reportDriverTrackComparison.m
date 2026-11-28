function summary = reportDriverTrackComparison(folder,options)
%REPORTDRIVERTRACKCOMPARISON Report production-driver runs without ranking failures.
arguments
    folder (1,1) string
    options.GeneratePlots (1,1) logical = true
end
saved=load(fullfile(folder,'comparison_checkpoint.mat'),'rows','options');
rows=saved.rows;
[~,last]=unique(string({rows.Key}),'last');rows=rows(sort(last));
maximumReferenceSpeed=NaN(numel(rows),1);
maximumActualLateralAcceleration=NaN(numel(rows),1);
referencePathErrorRMS=NaN(numel(rows),1);
referencePathErrorMaximum=NaN(numel(rows),1);
predictionStates=NaN(numel(rows),4);
for k=1:numel(rows)
    if strlength(rows(k).ResultFile)==0 || ~isfile(rows(k).ResultFile),continue;end
    loaded=load(rows(k).ResultFile,'result');r=loaded.result;
    [rows(k),r]=correctSavedSkidpadTiming(rows(k),r);
    rows(k)=checkSavedClosedFinish(rows(k),r);
    t=double(r.Time);
    rows(k).LateralErrorRMS=timeRMS(t,r.Track.LateralError);
    rows(k).SpeedErrorRMS=timeRMS(t,r.Vehicle.Ux-r.Track.ReferenceSpeed);
    rates=diff(r.Wheel.SteerAngle)./diff(t);
    rows(k).SteeringRateRMS=sqrt(sum(mean(rates.^2,2).*diff(t))/(t(end)-t(1)));
    maximumReferenceSpeed(k)=max(r.Track.ReferenceSpeed);
    maximumActualLateralAcceleration(k)=max(abs(r.Vehicle.Ay));
    referenceError=referenceTrackingError(r);
    referencePathErrorRMS(k)=timeRMS(t,referenceError);
    referencePathErrorMaximum(k)=max(abs(referenceError));
    if isfield(r,'DriverDebug') && isfield(r.DriverDebug,'FallbackActive') && ...
            isfield(r.DriverDebug,'PredictionFeasible')
        rows(k).FallbackFraction=timeMean(t,r.DriverDebug.FallbackActive);
        rows(k).PredictionFeasibleFraction=timeMean(t,r.DriverDebug.PredictionFeasible);
        fallback=logical(r.DriverDebug.FallbackActive);
        feasible=logical(r.DriverDebug.PredictionFeasible);
        predictionStates(k,:)=[timeMean(t,~fallback & feasible), ...
            timeMean(t,fallback & feasible),timeMean(t,fallback & ~feasible), ...
            timeMean(t,~fallback & ~feasible)];
    end
end
summary=struct2table(rows);
summary.ExecutionSecondsPerSimulationSecond=summary.SolverExecutionSeconds./summary.ExecutedSimulationSeconds;
summary.MaximumReferenceSpeed=maximumReferenceSpeed;
summary.MaximumActualLateralAcceleration=maximumActualLateralAcceleration;
summary.ReferencePathErrorRMS=referencePathErrorRMS;
summary.MaximumReferencePathError=referencePathErrorMaximum;
summary.NoFallbackFeasibleFraction=predictionStates(:,1);
summary.FallbackFeasibleFraction=predictionStates(:,2);
summary.FallbackInfeasibleFraction=predictionStates(:,3);
summary.NoFallbackInfeasibleFraction=predictionStates(:,4);
writetable(summary,fullfile(folder,'report_summary.csv'));
full=summary(summary.Phase=="full",:);
predictionDiagnostics=full(full.Passed & full.Driver~="reference_speed" & ...
    isfinite(full.NoFallbackFeasibleFraction), ...
    {'Key','Track','Driver','DynamicsModel','FallbackFraction','PredictionFeasibleFraction', ...
    'NoFallbackFeasibleFraction','FallbackFeasibleFraction','FallbackInfeasibleFraction', ...
    'NoFallbackInfeasibleFraction','ResultFile'});
writetable(predictionDiagnostics,fullfile(folder,'prediction_diagnostics.csv'));
comparisons=table;
for model=saved.options.DynamicsModels
    for track=saved.options.Tracks
        reference=full(full.Track==track & full.DynamicsModel==model & full.Driver=="reference_speed",:);
        if isempty(reference),continue;end
        for driver=saved.options.Drivers
            candidate=full(full.Track==track & full.DynamicsModel==model & full.Driver==driver,:);
            if isempty(candidate),continue;end
            valid=reference.Passed && candidate.Passed;
            delta=NaN;percentage=NaN;
            if valid
                delta=candidate.LapTime-reference.LapTime;
                percentage=100*delta/reference.LapTime;
            end
            comparisons=[comparisons;table(track,model,driver,valid,delta,percentage, ...
                VariableNames={'Track','DynamicsModel','Driver','BothQualified', ...
                'TimeDifferenceSeconds','TimeDifferencePercent'})]; %#ok<AGROW>
        end
    end
end
if ~isempty(comparisons),writetable(comparisons,fullfile(folder,'reference_differences.csv'));end
dynamicsDifferences=table;
for track=saved.options.Tracks
    for driver=saved.options.Drivers
        seven=full(full.Track==track & full.Driver==driver & full.DynamicsModel=="7DOF",:);
        ten=full(full.Track==track & full.Driver==driver & full.DynamicsModel=="10DOF",:);
        if isempty(seven) || isempty(ten),continue;end
        valid=seven.Passed && ten.Passed;
        delta=NaN;percentage=NaN;trackingDelta=NaN;executionRatio=NaN;
        if valid
            delta=ten.LapTime-seven.LapTime;percentage=100*delta/seven.LapTime;
            trackingDelta=ten.ReferencePathErrorRMS-seven.ReferencePathErrorRMS;
            executionRatio=ten.ExecutionSecondsPerSimulationSecond/seven.ExecutionSecondsPerSimulationSecond;
        end
        dynamicsDifferences=[dynamicsDifferences;table(track,driver,valid,delta,percentage, ...
            trackingDelta,executionRatio,VariableNames={'Track','Driver','BothQualified', ...
            'TimeDifferenceSeconds','TimeDifferencePercent','ReferencePathErrorRMSDifference', ...
            'NormalizedExecutionTimeRatio'})]; %#ok<AGROW>
    end
end
if ~isempty(dynamicsDifferences)
    writetable(dynamicsDifferences,fullfile(folder,'dynamics_differences.csv'));
end
fid=fopen(fullfile(folder,'driver_comparison_report.md'),'w','n','UTF-8');
cleanup=onCleanup(@()fclose(fid));
fprintf(fid,'# 三种驾驶员、多赛道、7DOF/10DOF 仿真对比\n\n');
fprintf(fid,'生成时间：%s。\n\n',string(datetime('now','Format','yyyy-MM-dd HH:mm:ss')));
fprintf(fid,'正式测试目标为 %d 组；已记录 %d 组，其中 %d 组通过完整资格判定。', ...
    numel(saved.options.Tracks)*numel(saved.options.Drivers)*numel(saved.options.DynamicsModels), ...
    height(full),sum(full.Passed));
fprintf(fid,'短测通过 %d/%d；短测不能证明整圈可用。\n\n', ...
    sum(summary.Passed & summary.Phase=="smoke"),sum(summary.Phase=="smoke"));
fprintf(fid,'## 对比条件与口径\n\n');
firstBudget=saved.options.MaximumPlanningSeconds;
if isfile(fullfile(folder,'run_manifest.json'))
    manifest=jsondecode(fileread(fullfile(folder,'run_manifest.json')));
    firstBudget=manifest.Options.MaximumPlanningSeconds;
end
if ~isempty(firstBudget) && isfinite(firstBudget)
    fprintf(fid,['本轮批测将单次最小时间规划限制为 %.0f 秒；生产默认配置为不限制求解时间。' ...
        '在该预算内未收敛的组合记录为规划失败，不能据此断言驾驶员与动力学模型不兼容。' ...
        '后续延长预算或复用初值的重测须与本轮冷启动结果分别记录。\n\n'], ...
        firstBudget);
end
fprintf(fid,['八字绕环原始运行若仅因整理后的里程突跳导致计时无效，' ...
    '使用保存的完整车辆轨迹和当时的赛道快照，重新投影并执行原资格判定。' ...
    '带 `_rescored` 后缀的结果记录该处理及原始文件路径，原文件保留。\n\n']);
fprintf(fid,['旧闭合赛道结果若在最后一个采样点（总里程减一个采样间距）提前结束，' ...
    '尚未到达真实起终点门线，则标记 `finish_gate_retest_required`，等待重新运行，' ...
    '暂不参与计时排名；这项复核不把旧终点判定问题归为驾驶员不可用。\n\n']);
fprintf(fid,['各组读取同一车辆字典、MF62 轮胎和独立复制的赛道数据；启用悬架运动学，' ...
    '标准求解器配置、输出不抽样。配置、结果、输入哈希和运行日志均保存在本目录。\n\n' ...
    '闭合赛道使用配置中的一圈测试；Endurance 结果对应单圈，未验证完整耐久赛程。' ...
    '仿真时间窗按 GGV 预计时长留出余量，资格判定仍要求实际完赛。\n\n' ...
    '闭合最小时间驾驶员在已接受规划时长的 1.15 倍加 2 秒处首次检查完赛；' ...
    '检查读取完整已执行轨迹，未完赛时继续计算至后续检查点或原运行时间窗。' ...
    '赛事计时仍按真实起终点门线截取，实际执行时长单独记录。\n\n' ...
    'reference_speed 使用 GGV 参考速度、Stanley 和 PI；ltv_mpc 使用自身 GGV 能力限制与五状态 LTV MPC；' ...
    'adaptive_autocross 使用非线性最小时间规划的局部解和机械执行器 NMPC。' ...
    '对比反映各完整驾驶员方案的默认表现；各自的规划路径和速度策略属于被测方案。\n\n' ...
    '默认参考驾驶员的规划上限为速度 28 m/s、加速度 8 m/s²、横向加速度 10.5 m/s²；' ...
    'LTV MPC 为速度 32 m/s（安全系数 0.95）、加速度 8 m/s²、横向加速度 13.5 m/s²（同样乘安全系数平方）。' ...
    '最小时间方案最终速度由非线性车辆、轮胎和执行器约束决定，GGV 速度线提供初值。' ...
    '因此计时差既包含规划激进程度的差异，也包含控制能力差异；它不是相同速度参考下的纯控制器排名。\n\n' ...
    '计时使用生产入口的赛事计时口径（八字绕环取规定计时段），并要求完赛、有限信号、' ...
    '车身包络未越界和输出步长符合资格判定。未通过的结果不参与速度排名。' ...
    '横向误差为车辆相对物理赛道中心线的偏移，主动优化走线也会产生偏移；' ...
    '不能把较小中心线偏移直接等同于更好的最短时间驾驶。RMS 和回退占比按时间积分。\n\n' ...
    'ReferencePathErrorRMS 按保存的物理赛道里程查询各驾驶员自己的目标走线，' ...
    '以目标走线法向计算车辆相对偏移；它与相对物理中心线的偏移分别列出。\n\n' ...
    'SimulationWallSeconds 包含仿真初始化、编译和求解；SolverExecutionSeconds 单独记录求解时间。' ...
    'PlanningSeconds 记录实际规划时间，缓存命中时为 0；首轮含编译，不能直接当作稳定实时计算预算。' ...
    'ExecutionSecondsPerSimulationSecond 使用实际执行的仿真时长归一化，' ...
    '避免把闭合最小时间驾驶员继续计算终点之后的时间与即时停止的驾驶员直接比较。\n\n']);
fprintf(fid,['正式批测期间若与规划诊断任务并发，计算耗时会受资源竞争影响。' ...
    '正式结果中的耗时用于运行记录；计算性能结论优先使用各后台计算任务结束后' ...
    '单独测得的相同仿真窗口结果。\n\n']);
autocrossRows=full(full.Track=="autocross" & strlength(full.ResultFile)>0,:);
enduranceRows=full(full.Track=="endurance" & strlength(full.ResultFile)>0,:);
if ~isempty(autocrossRows) && ~isempty(enduranceRows)
    autocrossRaw=load(autocrossRows.ResultFile(1),'result');
    enduranceRaw=load(enduranceRows.ResultFile(1),'result');
    if samePhysicalGeometry(autocrossRaw.result.Meta.Replay.Track,enduranceRaw.result.Meta.Replay.Track)
        fprintf(fid,['保存的实际赛道快照显示，当前 Autocross 与 Endurance 的坐标、曲率、' ...
            '赛道宽度及采样间距完全相同。它们对应同一几何的两种赛事配置，' ...
            'Endurance 在本次测试中提供单圈耐久计时验证；五种赛道选择包含四种不同几何。\n\n']);
    end
end
for equivalenceModel=saved.options.DynamicsModels
    equivalenceName="autocross_endurance_"+lower(equivalenceModel)+"_equivalence.json";
    equivalenceFile=fullfile(folder,equivalenceName);
    if ~isfile(equivalenceFile),continue;end
    equivalence=jsondecode(fileread(equivalenceFile));
    if equivalence.TimeVehicleWheelDriverDebugExactlyEqual && ...
            any(full.ResultFile==string(equivalence.AutocrossResult) & full.Passed) && ...
            any(full.ResultFile==string(equivalence.EnduranceResult) & full.Passed)
        fprintf(fid,['%s 最小时间方案的 Autocross 与 Endurance 首圈记录中，Time、Vehicle、Wheel 和 DriverDebug ' ...
            '逐项完全相同。两者计时分别为 %.6f 秒与 %.6f 秒，差异来自赛事计时口径，' ...
            '不能据此认为同一几何上的驾驶表现有改善。该复核保存在 %s。\n\n'], ...
            equivalenceModel,equivalence.AutocrossTime,equivalence.EnduranceTime,equivalenceName);
    end
end
modelEvidenceFile=fullfile(folder,'model_reference_audit','model_reference_audit.json');
if isfile(modelEvidenceFile)
    evidence=jsondecode(fileread(modelEvidenceFile));
    fprintf(fid,'## 模型源文件引用检查\n\n');
    fprintf(fid,['直接读取六个顶层 SLX 和两个 Plant 的 XML 模型引用字段，' ...
        '复核驾驶员、控制器、Plant 与车辆核心模型的连接。检查结果及 XML 快照保存在 model_reference_audit。' ...
        '该结构检查与完整运行资格分别列出。全部引用匹配：%d。\n\n'],evidence.AllVerified);
    fprintf(fid,'| 驾驶员 | 动力学 | 顶层模型 | Plant | 车辆核心 |\n');
    fprintf(fid,'|---|---|---|---|---|\n');
    for k=1:numel(evidence.TopModels)
        entry=evidence.TopModels(k);
        fprintf(fid,'| %s | %s | %s | %s | %s |\n', ...
            entry.Driver,entry.DynamicsModel,entry.TopModel,entry.PlantModel,entry.CoreModel);
    end
    fprintf(fid,'\n');
end
testEvidenceFile=fullfile(folder,'test_artifact_audit.json');
if isfile(testEvidenceFile)
    evidence=jsondecode(fileread(testEvidenceFile));
    fprintf(fid,'## 已保存的检查记录\n\n');
    fprintf(fid,['下表从原生 matlab.unittest.TestResult 记录复核；各文件对应不同修复阶段，' ...
        '重叠用例不计为新增独立覆盖。完整赛事资格与统一窗口耗时测试分别验收。\n\n']);
    fprintf(fid,'| 检查文件 | 通过 | 总数 | 未完成 |\n');
    fprintf(fid,'|---|---:|---:|---:|\n');
    for k=1:numel(evidence.Records)
        entry=evidence.Records(k);[~,name,extension]=fileparts(entry.File);
        fprintf(fid,'| %s%s | %d | %d | %d |\n',name,extension,entry.Passed,entry.Total,entry.Incomplete);
    end
    fprintf(fid,'\n');
end
fprintf(fid,'## 正式测试结果\n\n');
fprintf(fid,'| 赛道 | 动力学 | 驾驶员 | 资格 | 完赛 | 赛事计时 s | 最大越界 m | 中心线偏移 RMS m | 目标走线偏移 RMS m | 速度误差 RMS m/s | 求解耗时 s | 回退占比 | 预测可行占比 |\n');
fprintf(fid,'|---|---|---|---|---|---:|---:|---:|---:|---:|---:|---:|---:|\n');
for k=1:height(full)
    r=full(k,:);
    fprintf(fid,'| %s | %s | %s | %s | %d | %.3f | %.4g | %.3f | %.3f | %.3f | %.3f | %.3f | %.3f |\n', ...
        r.Track,r.DynamicsModel,r.Driver,passLabel(r.Passed),r.Completed,r.LapTime, ...
        r.MaximumEnvelopeViolation,r.LateralErrorRMS,r.ReferencePathErrorRMS, ...
        r.SpeedErrorRMS,r.SolverExecutionSeconds,r.FallbackFraction,r.PredictionFeasibleFraction);
end
precheckFile=fullfile(folder,'accepted_track_precheck','qualification_evidence.json');
if isfile(precheckFile)
    precheck=jsondecode(fileread(precheckFile));
    fprintf(fid,'\n## 额外完整圈验证\n\n');
    fprintf(fid,['Autocross / adaptive_autocross / 7DOF：完整圈资格 %s，计时 %.3f 秒，' ...
        '最大车辆包络越界 %.4g 米，目标走线偏移 RMS %.4f 米，' ...
        '回退占比 %.2f%%，预测可行占比 %.2f%%。'],passLabel(precheck.Qualified),precheck.LapTime, ...
        precheck.MaximumEnvelopeViolation,precheck.ReferencePathErrorRMS, ...
        100*precheck.FallbackFraction,100*precheck.PredictionFeasibleFraction);
    imported=isfield(precheck,'ResultFile') && any(full.ResultFile==string(precheck.ResultFile) & full.Passed);
    if imported
        fprintf(fid,'配置、输入哈希及赛道几何复核一致后，该完整圈资格结果已纳入主矩阵。');
    else
        fprintf(fid,'该结果单独保留，尚未计入主矩阵完成数。');
    end
    fprintf(fid,'运行时与规划任务并发，计算耗时不用于性能排名。\n\n');
    if isfield(precheck,'ResultFile')
        fprintf(fid,'原始结果：`%s`。\n\n',precheck.ResultFile);
    end
end
fprintf(fid,'\n## 驾驶员方案差距\n\n');
fprintf(fid,['以下范围只使用本次已合格的组合；不同赛事的秒数分别比较。' ...
    '相对参考驾驶员的百分比包含默认规划策略的差异。回退和预测可行占比按时间加权，' ...
    '未保存相应信号的驾驶员不列该项。\n\n']);
for driver=saved.options.Drivers
    qualified=full(full.Driver==driver & full.Passed,:);
    fprintf(fid,'- %s：正式合格 %d/%d。',driver,height(qualified), ...
        numel(saved.options.Tracks)*numel(saved.options.DynamicsModels));
    paired=table;
    if ~isempty(comparisons)
        paired=comparisons(comparisons.Driver==driver & comparisons.BothQualified,:);
    end
    if driver~="reference_speed" && ~isempty(paired)
        gain=-paired.TimeDifferencePercent;
        fprintf(fid,'与参考驾驶员成对合格的 %d 组中，计时改善范围 %.2f%% 至 %.2f%%。', ...
            height(paired),min(gain),max(gain));
    end
    fallback=qualified.FallbackFraction(isfinite(qualified.FallbackFraction));
    feasible=qualified.PredictionFeasibleFraction(isfinite(qualified.PredictionFeasibleFraction));
    if ~isempty(fallback),fprintf(fid,'回退占比范围 %.2f%% 至 %.2f%%。',100*min(fallback),100*max(fallback));end
    if ~isempty(feasible),fprintf(fid,'预测可行占比范围 %.2f%% 至 %.2f%%。',100*min(feasible),100*max(feasible));end
    fprintf(fid,'\n');
end
fprintf(fid,'\n## 回退分支与预测可行性\n\n');
fprintf(fid,['下表将正式合格轨迹中的两个调试标志交叉统计，四种状态的时间占比合计为 100%%。' ...
    '回退分支触发后，返回的控制序列仍可能满足预测约束，因此回退占比不能直接视为预测失败率。' ...
    '标志在两次优化之间保持最近一次求解的状态，表示仿真时间占比，不能视为求解次数占比。' ...
    '预测不可行也不能直接视为实际车辆越界；实际车辆约束由完整轨迹另行验收。\n\n']);
fprintf(fid,'| 赛道 | 驾驶员 | 动力学 | 未回退且可行 %% | 回退且可行 %% | 回退且不可行 %% | 未回退且不可行 %% |\n');
fprintf(fid,'|---|---|---|---:|---:|---:|---:|\n');
for k=1:height(predictionDiagnostics)
    r=predictionDiagnostics(k,:);
    fprintf(fid,'| %s | %s | %s | %.2f | %.2f | %.2f | %.2f |\n', ...
        r.Track,r.Driver,r.DynamicsModel,100*r.NoFallbackFeasibleFraction, ...
        100*r.FallbackFeasibleFraction,100*r.FallbackInfeasibleFraction, ...
        100*r.NoFallbackInfeasibleFraction);
end
fprintf(fid,'\n## 相对参考驾驶员的差距\n\n');
if ~isempty(comparisons)
    for k=1:height(comparisons)
        r=comparisons(k,:);
        if r.BothQualified && r.Driver~="reference_speed"
            fprintf(fid,'- %s / %s / %s：计时差 %.3f s（%+.2f%%）。\n', ...
                r.Track,r.DynamicsModel,r.Driver,r.TimeDifferenceSeconds,r.TimeDifferencePercent);
        end
    end
end
fprintf(fid,'\n## 同一驾驶员的 10DOF 与 7DOF 差异\n\n');
fprintf(fid,'计时差和目标走线偏移差均为 10DOF 减 7DOF；求解耗时比使用实际执行时长归一化。\n\n');
if ~isempty(dynamicsDifferences)
    for k=1:height(dynamicsDifferences)
        r=dynamicsDifferences(k,:);
        if r.BothQualified
            fprintf(fid,'- %s / %s：计时差 %+.3f s（%+.3f%%），目标走线偏移 RMS 差 %+.4f m，归一化求解耗时比 %.2f。\n', ...
                r.Track,r.Driver,r.TimeDifferenceSeconds,r.TimeDifferencePercent, ...
                r.ReferencePathErrorRMSDifference,r.NormalizedExecutionTimeRatio);
        end
    end
end
fprintf(fid,'\n## 未通过或尚未运行的组合\n\n');
for model=saved.options.DynamicsModels
    for track=saved.options.Tracks
        for driver=saved.options.Drivers
            found=find(full.Track==track & full.DynamicsModel==model & full.Driver==driver,1);
            if isempty(found)
                fprintf(fid,'- %s / %s / %s：尚未运行。\n',track,model,driver);
            elseif ~full.Passed(found)
                fprintf(fid,'- %s / %s / %s：%s %s\n',track,model,driver, ...
                    full.FailedChecks(found),full.ErrorMessage(found));
            end
        end
    end
end
continuationFile=fullfile(folder,'planning_continuation','continuation_results.mat');
if isfile(continuationFile)
    continuation=load(continuationFile);
    fprintf(fid,'\n## 延续规划的独立记录\n\n');
    fprintf(fid,['以下求解复用同一物理配置下的迭代初值，继续执行原约束、最优性和积分网格验收。' ...
        '这些耗时应另计；后续仿真命中缓存时的 0 秒规划不代表冷启动求解成本。\n\n']);
    if isinf(continuation.options.MaximumSolveSeconds)
        fprintf(fid,'延续阶段使用生产默认的不限制规划求解时间配置。\n\n');
    else
        fprintf(fid,'延续阶段的单次求解预算为 %.0f 秒。\n\n',continuation.options.MaximumSolveSeconds);
    end
    fprintf(fid,'| 赛道 | 规划接受 | 约束残差 | 最优性指标 | 本次求解 s |\n');
    fprintf(fid,'|---|---|---:|---:|---:|\n');
    planningRows=continuation.outcomes;
    if isfield(continuation,'attempts'),planningRows=continuation.attempts;end
    for k=1:numel(planningRows)
        r=planningRows(k);
        fprintf(fid,'| %s | %d | %.4g | %.4g | %.3f |\n', ...
            r.Track,r.Accepted,r.ConstraintViolation,r.FirstOrderOptimality,r.SolveSeconds);
    end
end
diagnosticFolder=fullfile(folder,'planning_diagnostics');
replacementFile=fullfile(diagnosticFolder,'fsg2026_replacement_reason.json');
if isfile(replacementFile)
    replacement=jsondecode(fileread(replacementFile));
    fprintf(fid,'\n## FSG 求解路径切换与额外成本\n\n');
    fprintf(fid,['默认延续任务由测试程序主动取消，以复用独立检查后更接近验收的初值。' ...
        '取消前快照的独立最优性为 %.4g，候选初值为 %.4g；物理约束和验收阈值保持原值。' ...
        '该次取消不能归类为驾驶员与动力学模型不兼容。旧快照、日志及切换原因保存在 planning_diagnostics。\n\n'], ...
        replacement.OldIndependentOptimality,replacement.NewIndependentOptimality);
    fprintf(fid,['interior-point 结果提供初值；只有生产 prepareMechanicalDriverScenario 接受并写入的规划缓存' ...
        '用于正式仿真。额外求解耗时另列，不能以随后缓存命中的 0 秒规划替代。\n\n']);
    fprintf(fid,'| 路径 | 状态 | 生产规划接受 | 约束残差 | 本路径最优性指标 | 本次耗时 s |\n');
    fprintf(fid,'|---|---|---|---:|---:|---:|\n');
    paths=["interior_point_status.json","sparse_seed_status.json", ...
        "soc_seed_status.json","soc_seed_production_status.json", ...
        "ip_polish_status.json","ip_polish_production_status.json"];
    pathLabels=["interior-point 初值","稀疏 SQP 生产验收", ...
        "二阶修正候选初值","修正初值的生产验收", ...
        "内点算法继续优化初值","内点优化初值的生产验收"];
    for k=1:numel(paths)
        statusFile=fullfile(diagnosticFolder,paths(k));
        if ~isfile(statusFile),continue;end
        status=jsondecode(fileread(statusFile));acceptedLabel="仅候选初值";
        if k==2 || k==4 || k==6
            acceptedLabel="待验收";
            if isfield(status,'Accepted'),acceptedLabel=passLabel(status.Accepted);end
        end
        fprintf(fid,'| %s | %s | %s | %.4g | %.4g | %.3f |\n', ...
            pathLabels(k),status.State,acceptedLabel,numericField(status,'ConstraintViolation'), ...
            numericField(status,'FirstOrderOptimality'),numericField(status,'WallSeconds'));
    end
end
benchmarkFolder=fullfile(folder,'runtime_fair_benchmark');
benchmarkFile=fullfile(benchmarkFolder,'runtime_benchmark.mat');
benchmarkScope=fullfile(benchmarkFolder,'validation_scope.json');
benchmarkReady=false;
if isfile(benchmarkFile) && isfile(benchmarkScope)
    scope=jsondecode(fileread(benchmarkScope));
    if isfield(scope,'PerformanceComparisonEligible') && scope.PerformanceComparisonEligible
        benchmark=load(benchmarkFile,'summary','options');
        measured=benchmark.summary;
        assert(all(measured.Passed) && ...
            all(abs(measured.ExecutedSimulationSeconds-benchmark.options.DurationSeconds)<=1e-6), ...
            'FSAE:DriverComparison:InvalidBenchmark','The benchmark measurement windows are invalid.');
        benchmarkReady=true;
        fprintf(fid,'\n## 相同仿真窗口的计算耗时\n\n');
        fprintf(fid,['正式批测及本次规划任务结束后，在 %s 上逐组预热 %.0f 秒，' ...
            '再分别测量 %.0f 秒仿真窗口；本测试只比较计算耗时，不能证明整圈可用。' ...
            '初始化耗时另列，求解耗时比为计算秒数除以实际执行的仿真秒数。' ...
            '它反映本机短时测量，未验证实车控制器的实时预算。\n\n'], ...
            benchmark.options.Track,benchmark.options.WarmupSeconds,benchmark.options.DurationSeconds);
        fprintf(fid,'| 驾驶员 | 动力学 | 求解耗时 s | 执行仿真时长 s | 求解耗时比 | 初始化 s |\n');
        fprintf(fid,'|---|---|---:|---:|---:|---:|\n');
        for k=1:height(measured)
            r=measured(k,:);
            fprintf(fid,'| %s | %s | %.3f | %.3f | %.3f | %.3f |\n', ...
                r.Driver,r.DynamicsModel,r.SolverExecutionSeconds, ...
                r.ExecutedSimulationSeconds,r.ExecutionSecondsPerSimulationSecond,r.InitializationSeconds);
        end
    end
end
if isempty(full) || ~options.GeneratePlots,return;end
plotTheme=struct('plotColors',[0 0.447 0.741;0.85 0.325 0.098;0.929 0.694 0.125]);
for model=saved.options.DynamicsModels
    subset=full(full.DynamicsModel==model,:);
    fig=figure('Visible','on','Position',[50,50,1200,750]);
    theme(fig,'light');colororder(fig,plotTheme.plotColors);
    tiledlayout(fig,2,2);
    metrics=["LapTime","MaximumEnvelopeViolation", ...
        "ExecutionSecondsPerSimulationSecond","ReferencePathErrorRMS"];
    labels=["Qualified event time (s)","Maximum envelope violation (m)", ...
        "Recorded full-run cost (s/s; concurrency affected)","Reference path offset RMS (m)"];
    for m=1:numel(metrics)
        values=NaN(numel(saved.options.Tracks),numel(saved.options.Drivers));
        for i=1:numel(saved.options.Tracks)
            for j=1:numel(saved.options.Drivers)
                found=find(subset.Track==saved.options.Tracks(i) & ...
                    subset.Driver==saved.options.Drivers(j),1);
                if ~isempty(found) && (m~=1 || subset.Passed(found))
                    values(i,j)=subset.(metrics(m))(found);
                end
            end
        end
        ax=nexttile;bar(ax,values);grid(ax,'on');title(ax,labels(m));
        if m==2 && any(isfinite(values),'all') && all(values(isfinite(values))==0)
            text(ax,0.5,0.55,"All recorded violations are zero", ...
                'Units','normalized','HorizontalAlignment','center');
        end
        xticks(ax,1:numel(saved.options.Tracks));xticklabels(ax,saved.options.Tracks);
        if m==1,legend(ax,saved.options.Drivers,'Interpreter','none','Location','best');end
    end
    sgtitle(fig,model+" production driver comparison ("+sum(subset.Passed)+ ...
        "/"+height(subset)+" qualified)");
    exportgraphics(fig,fullfile(folder,'overview_'+model+'.png'),'Resolution',160);
    for track=saved.options.Tracks
        candidates=subset(subset.Track==track & strlength(subset.ResultFile)>0,:);
        if isempty(candidates),continue;end
        fig=figure('Visible','on','Position',[50,50,1200,750]);
        theme(fig,'light');colororder(fig,plotTheme.plotColors);
        tiledlayout(fig,3,1);
        axesList=[nexttile,nexttile,nexttile];
        for k=1:height(candidates)
            loaded=load(candidates.ResultFile(k),'result');r=loaded.result;
            label=candidates.Driver(k)+" ("+passLabel(candidates.Passed(k))+")";
            data={r.Vehicle.Ux,r.Track.LateralError,r.Wheel.SteerAngle(:,1)*180/pi};
            for m=1:3
                hold(axesList(m),'on');plot(axesList(m),r.Track.EventDistance,data{m},'DisplayName',label);
            end
        end
        ylabels=["Longitudinal speed (m/s)","Centerline offset (m)","FL steer angle (deg)"];
        for m=1:3
            grid(axesList(m),'on');ylabel(axesList(m),ylabels(m));xlabel(axesList(m),'Course progress (m)');
        end
        legend(axesList(1),'Interpreter','none','Location','best');sgtitle(fig,track+" / "+model);
        exportgraphics(fig,fullfile(folder,'trace_'+track+'_'+model+'.png'),'Resolution',160);
    end
end
if benchmarkReady
    fig=figure('Visible','on','Position',[50,50,1200,550]);
    theme(fig,'light');colororder(fig,plotTheme.plotColors);
    tiledlayout(fig,1,2);
    metrics=["ExecutionSecondsPerSimulationSecond","InitializationSeconds"];
    labels=["Solver seconds per simulated second","Initialization (s)"];
    for m=1:numel(metrics)
        values=NaN(numel(benchmark.options.Drivers),numel(benchmark.options.DynamicsModels));
        for i=1:numel(benchmark.options.Drivers)
            for j=1:numel(benchmark.options.DynamicsModels)
                found=find(measured.Driver==benchmark.options.Drivers(i) & ...
                    measured.DynamicsModel==benchmark.options.DynamicsModels(j),1);
                values(i,j)=measured.(metrics(m))(found);
            end
        end
        ax=nexttile;
        if m==1
            bars=bar(ax,values,'BaseValue',min(values,[],'all')/2);
            ax.YScale='log';title(ax,labels(m)+" (log scale)");
            for series=1:numel(bars)
                text(ax,bars(series).XEndPoints,bars(series).YEndPoints*1.12, ...
                    compose('%.3f',bars(series).YData),'HorizontalAlignment','center');
            end
        else
            bar(ax,values);title(ax,labels(m));
        end
        grid(ax,'on');
        xticks(ax,1:numel(benchmark.options.Drivers));
        xticklabels(ax,benchmark.options.Drivers);ax.TickLabelInterpreter='none';
        legend(ax,benchmark.options.DynamicsModels,'Interpreter','none','Location','best');
    end
    sgtitle(fig,"Sequential warm benchmark: "+benchmark.options.DurationSeconds+" simulated seconds per case");
    exportgraphics(fig,fullfile(folder,'runtime_fair_benchmark.png'),'Resolution',160);
end
end

function values=referenceTrackingError(result)
track=result.Meta.Replay.Track;
x=track.X;y=track.Y;heading=track.Heading;
if isfield(track,'ReferencePathValid') && track.ReferencePathValid && ...
        isfield(track,'ReferenceX') && ~isempty(track.ReferenceX)
    x=track.ReferenceX;y=track.ReferenceY;heading=track.ReferenceHeading;
end
source=(0:numel(x)-1)'*double(track.SampleDistance);
station=double(result.Track.PathS(:));
referenceX=interp1(source,double(x(:)),station,'linear','extrap');
referenceY=interp1(source,double(y(:)),station,'linear','extrap');
direction=interp1(source,unwrap(double(heading(:))),station,'linear','extrap');
values=-sin(direction).*(double(result.Vehicle.X(:))-referenceX)+ ...
    cos(direction).*(double(result.Vehicle.Y(:))-referenceY);
end

function equal=samePhysicalGeometry(first,second)
fields={'X','Y','Heading','Curvature','LeftHalfWidth','RightHalfWidth','Length','SampleDistance','IsClosed'};
equal=true;
for k=1:numel(fields)
    if ~isfield(first,fields{k}) || ~isfield(second,fields{k}) || ...
            ~isequaln(first.(fields{k}),second.(fields{k}))
        equal=false;return
    end
end
end

function row=checkSavedClosedFinish(row,result)
track=result.Meta.Replay.Track;
if row.Phase~="full" || ~track.IsClosed || ~row.Passed,return;end
target=double(track.Length)*double(result.Config.Track.NumberOfLaps);
if result.Track.EventDistance(end)>=target-1e-3,return;end
row.Passed=false;row.LapTime=NaN;
row.FailedChecks="finish_gate_retest_required";
row.ErrorIdentifier="FSAE:DriverComparison:FinishGateRetestRequired";
row.ErrorMessage="Saved trace ended before the physical closed-track finish gate; a fresh run is required.";
end

function [row,result]=correctSavedSkidpadTiming(row,result)
if row.Phase~="full" || row.Track~="skidpad" || ...
        result.Metrics.EventTiming.IsValid || ~result.Meta.Completed || ...
        result.Metrics.EventTiming.FailureReason~= ...
        "EventDistance contains an implausible timing-index jump."
    return
end
track=result.Meta.Replay.Track;
assert(result.Track.ReportedPathS(end)>=track.Length-1e-3 && ...
    max(abs(diff(result.Track.ReportedPathS)))<=10, ...
    'FSAE:DriverComparison:IncompleteTrace','The saved trace does not prove complete continuous course traversal.');
time=result.Time;
vehicle=struct('X',timeseries(result.Vehicle.X,time), ...
    'Y',timeseries(result.Vehicle.Y,time),'Psi',timeseries(result.Vehicle.Psi,time), ...
    'Ux',timeseries(result.Vehicle.Ux,time),'Uy',timeseries(result.Vehicle.Uy,time));
signal=Simulink.SimulationData.Signal;signal.Name='VehicleState';signal.Values=vehicle;
signal.BlockPath=Simulink.SimulationData.BlockPath('saved_trace/VehicleState');
dataset=Simulink.SimulationData.Dataset;dataset=dataset.addElement(signal);
out=Simulink.SimulationOutput;out.tout=time;out.yout=dataset;
scenario=struct('Track',track,'NumberOfLaps',result.Config.Track.NumberOfLaps, ...
    'Event',result.Meta.Event,'ID',result.Meta.ScenarioID);
corrected=collectLapSimulationResults(out,scenario,result.Config);
result.Track.PathS=corrected.Track.PathS;
result.Track.EventDistance=corrected.Track.EventDistance;
result.Track.LapIndex=corrected.Track.LapIndex;
result.Track.Progress=corrected.Track.Progress;
result.Metrics.EventTiming=corrected.Metrics.EventTiming;
result.Metrics.LapTime=corrected.Metrics.LapTime;
result.Meta.Valid=isempty(result.Meta.TimeIssue) && ...
    isempty(result.Meta.NonFiniteSignals) && isempty(result.Meta.DimensionIssues) && ...
    isempty(result.Meta.MissingTopLevelOutputs);
if row.Driver=="adaptive_autocross"
    result.Metrics.GGVLapTimeRatio=result.Metrics.LapTime/result.Metrics.GGVLapTime;
    qualification=validateAdaptiveAutocrossResult(result,ThrowOnFailure=false);
    result.Meta.AdaptiveQualificationPassed=qualification.Passed;
    result.Meta.AdaptiveQualificationFailedChecks=qualification.FailedChecks;
else
    qualification=validateReferenceSpeedResult(result,ThrowOnFailure=false);
    result.Meta.ReferenceQualificationPassed=qualification.Passed;
    result.Meta.ReferenceQualificationFailedChecks=qualification.FailedChecks;
end
result.Meta.Valid=result.Meta.Valid && qualification.Passed;
original=row.ResultFile;
[parent,name,extension]=fileparts(original);
rescored=fullfile(parent,name+'_rescored'+extension);
result.Meta.TimingCorrection=struct('OriginalResultFile',original, ...
    'Method','Reproject complete saved Vehicle.X/Y on captured track using physical search distance', ...
    'ProjectionSearchDistance',result.Config.Driver.ProjectionSearchDistance, ...
    'AppliedAt',string(datetime('now')));
result.Meta.ResultFile=rescored;
save(rescored,'result','-v7.3');
row.ResultFile=rescored;row.Valid=result.Meta.Valid;
row.LapTime=result.Metrics.LapTime;row.Passed=row.Valid && row.Completed;
row.FailedChecks=strjoin(qualification.FailedChecks,', ');
end

function value=timeRMS(t,data)
value=sqrt(timeMean(t,double(data).^2));
end
function value=timeMean(t,data)
value=trapz(t,double(data))/(t(end)-t(1));
end
function label=passLabel(passed)
if passed,label="PASS";else,label="FAIL";end
end

function value=numericField(data,name)
value=NaN;
if isfield(data,name),value=double(data.(name));end
end
