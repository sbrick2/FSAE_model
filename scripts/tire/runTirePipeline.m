function result = runTirePipeline(options)
%RUNTIREPIPELINE Audit, fit, report and install the TTC tire profile database.
%   Supports all installed TTC rounds (Round 6, Round 8, Round 9):
%   - Tires with both Cornering and Drive/Brake/Combined runs are fitted
%     directly across pure lateral, pure longitudinal, combined slip, and 5D map.
%   - Cornering-only 16-inch tires are fitted on their target lateral data
%     with same-compound 10-inch proxies for longitudinal and combined slip.

arguments
    options.ProjectRoot (1, 1) string = defaultProjectRoot()
    options.GenerateFigures (1, 1) logical = false
    options.InstallDictionary (1, 1) logical = true
    options.ProfileScope (1, 1) string {mustBeMember(options.ProfileScope, ["all", "default_only"])} = "all"
end

projectRoot = options.ProjectRoot;
ttcRoot = resolveTTCRoot(projectRoot);
dataOutput = fullfile(projectRoot, "data", "TireData");
resultOutput = fullfile(projectRoot, "results", "quasi_static", "ggv", "tire_model");
figureOutput = fullfile(resultOutput, "figures");
createFolder(dataOutput);
createFolder(resultOutput);
createFolder(figureOutput);

inventory = auditTTCData(ttcRoot);
inventoryPath = fullfile(dataOutput, "ttc_inventory.csv");
writetable(inventory, inventoryPath);

groups = collectTireGroups(inventory);
if options.ProfileScope == "default_only"
    groups = groups(1);
end

proxyCache = containers.Map("KeyType", "char", "ValueType", "any");
profiles = repmat(emptyProfile(), 0, 1);
allMetrics = table;
cleaningAudit = table;
plotFiles = strings(0, 1);

for index = 1:numel(groups)
    g = groups(index);
    metadata = profileMetadata(g.Round, g.TireID, index == 1);
    if g.HasCornering && g.HasDrive
        [target, targetAudit] = loadFullTargetDataset(inventory, g.Round, g.TireID);
        cleaningAudit = [cleaningAudit; targetAudit]; %#ok<AGROW>
        [profile, metrics] = fitTTCProfile(target, struct(), metadata);
        validationData = target.CornerValidation;
    elseif g.HasCornering
        [target, targetAudit] = loadCorneringOnlyDataset(inventory, g.Round, g.TireID);
        cleaningAudit = [cleaningAudit; targetAudit]; %#ok<AGROW>
        [proxyRound, proxyTireID] = resolveProxyForCorneringTire(g.Round, g.TireID, metadata.RimWidthIn, inventory);
        cacheKey = char(sprintf("R%d|%s", proxyRound, proxyTireID));
        if isKey(proxyCache, cacheKey)
            proxy = proxyCache(cacheKey);
        else
            [proxy, proxyAudit] = loadProxyDataset(inventory, proxyRound, proxyTireID);
            proxyCache(cacheKey) = proxy;
            cleaningAudit = [cleaningAudit; proxyAudit]; %#ok<AGROW>
        end
        [profile, metrics] = fitTTCProfile(target, proxy, metadata);
        validationData = target.Validation;
    else
        continue
    end
    profiles(end + 1, 1) = profile; %#ok<AGROW>
    allMetrics = [allMetrics; metrics]; %#ok<AGROW>
    if options.GenerateFigures
        plotPath = fullfile(figureOutput, profile.Name + ".fig");
        comparisonPlotFiles = plotTTCFitComparison(profile, validationData, plotPath);
        plotFiles = [plotFiles; comparisonPlotFiles]; %#ok<AGROW>
    end
end

assert(~isempty(profiles), "FSAE:TireModel:NoFittedProfiles", ...
    "No valid tire profiles were fitted from %s.", ttcRoot);
profileNames = string({profiles.Name});
assert(numel(unique(profileNames)) == numel(profileNames), ...
    "FSAE:TireModel:DuplicateProfileName", ...
    "Generated tire profile names must be unique.");

database = struct( ...
    Version = "TireModelMultiRound", ...
    GeneratedAt = string(datetime("now", Format = "yyyy-MM-dd'T'HH:mm:ss")), ...
    TargetTire = profiles(1).TireID, ...
    TargetData = "TTC Round 6 / Round 8 / Round 9 multi-tire database", ...
    LongitudinalProxy = "Same-compound 10-inch proxies for cornering-only 16-inch tires; self-measured for all others", ...
    LongitudinalProxyRationale = ...
        "Tires with drive/brake runs use self-measured longitudinal & combined data; 16-inch cornering-only tires use matching compound & rim width 10-inch proxies", ...
    Profiles = profiles, ...
    DefaultProfileIndex = uint16(1), ...
    Limitations = [ ...
        "16-inch Hoosier 43070/43075 tires have no drive/brake TTC runs and use matching-compound 10-inch proxies for longitudinal/combined channels"; ...
        "Runtime tire pressure is frozen to the selected profile value"; ...
        "Switching between 16-inch, 18-inch, and 20/20.5-inch tires does not automatically overwrite Vehicle.TireRadius in VehicleData.sldd"; ...
        "Default vehicle selection remains Round9_43075_R20_Rim7"]);

modelDataPath = fullfile(dataOutput, "TireModelData.mat");
metricsPath = fullfile(resultOutput, "tire_fit_metrics.csv");
auditPath = fullfile(resultOutput, "tire_cleaning_audit.csv");
writetable(allMetrics, metricsPath);
writetable(cleaningAudit, auditPath);
save(modelDataPath, "database", "allMetrics", "inventory", "cleaningAudit", "-v7.3");

selection = struct;
if options.InstallDictionary
    selection = installTireData(database, fullfile(projectRoot, "data", "VehicleData.sldd"));
end
reportPath = fullfile(projectRoot, "data", "TireData", "TTC_Tire_Model_Report.md");
writeTireReport(reportPath, database, allMetrics, plotFiles);

result = struct( ...
    Passed = true, ...
    DatabasePath = string(modelDataPath), ...
    InventoryPath = string(inventoryPath), ...
    MetricsPath = string(metricsPath), ...
    CleaningAuditPath = string(auditPath), ...
    ReportPath = string(reportPath), ...
    ProfileCount = numel(profiles), ...
    Selection = selection);
fprintf("TireModel tire pipeline completed: %d profiles.\n", numel(profiles));
end

function ttcRoot = resolveTTCRoot(projectRoot)
candidate = fullfile(projectRoot, "data", "TireData", "TTC");
if isfolder(candidate)
    ttcRoot = candidate;
else
    ttcRoot = fullfile(projectRoot, "TTC");
end
end

function groups = collectTireGroups(inventory)
[groupIds, rounds, tireIds] = findgroups(inventory.Round, inventory.TireID);
count = max(groupIds);
raw = repmat(struct("Round", NaN, "TireID", "", "Name", "", ...
    "HasCornering", false, "HasDrive", false, "IsDefault", false), count, 1);
for k = 1:count
    sub = inventory(groupIds == k, :);
    hasCorner = any(sub.TestType == "Cornering");
    hasDrive = any(sub.TestType == "Drive/Brake/Combined");
    meta = profileMetadata(rounds(k), tireIds(k), false);
    isDef = (rounds(k) == 9) && (tireIds(k) == "Hoosier 43075 16x7.5-10 R20, 7 inch rim");
    raw(k) = struct( ...
        Round = rounds(k), ...
        TireID = tireIds(k), ...
        Name = meta.Name, ...
        HasCornering = hasCorner, ...
        HasDrive = hasDrive, ...
        IsDefault = isDef);
end
raw = raw([raw.HasCornering]);
defaultMask = [raw.IsDefault];
assert(nnz(defaultMask) == 1, "FSAE:TireModel:DefaultProfile", ...
    "Expected exactly one default Round 9 43075 R20 7-inch profile.");
others = raw(~defaultMask);
% 按 Round 降序、Name 升序稳定排列其余轮胎
sortTable = table(-[others.Round].', string({others.Name}).', (1:numel(others)).', ...
    'VariableNames', ["NegRound", "Name", "Idx"]);
sortTable = sortrows(sortTable, ["NegRound", "Name"]);
groups = [raw(defaultMask); others(sortTable.Idx)];
end

function [target, audit] = loadFullTargetDataset(inventory, roundNum, tireID)
cornerRows = inventory(inventory.Round == roundNum & inventory.TireID == tireID & ...
    inventory.TestType == "Cornering", :);
driveRows = inventory(inventory.Round == roundNum & inventory.TireID == tireID & ...
    inventory.TestType == "Drive/Brake/Combined", :);
[target.CornerTrain, target.CornerValidation, a1] = loadSplitRuns(cornerRows, "TargetCorner");
[target.DriveTrain, target.DriveValidation, a2] = loadSplitRuns(driveRows, "TargetDrive");
audit = [a1; a2];
end

function [target, audit] = loadCorneringOnlyDataset(inventory, roundNum, tireID)
rows = inventory(inventory.Round == roundNum & inventory.TireID == tireID & ...
    inventory.TestType == "Cornering", :);
[target.Train, target.Validation, audit] = loadSplitRuns(rows, "Target");
end

function [proxy, audit] = loadProxyDataset(inventory, proxyRound, proxyTireID)
cornerRows = inventory(inventory.Round == proxyRound & inventory.TireID == proxyTireID & ...
    inventory.TestType == "Cornering", :);
driveRows = inventory(inventory.Round == proxyRound & inventory.TireID == proxyTireID & ...
    inventory.TestType == "Drive/Brake/Combined", :);
[proxy.CornerTrain, proxy.CornerValidation, a1] = loadSplitRuns(cornerRows, "ProxyCorner");
[proxy.DriveTrain, proxy.DriveValidation, a2] = loadSplitRuns(driveRows, "ProxyDrive");
proxy.TireID = proxyTireID;
audit = [a1; a2];
end

function [proxyRound, proxyTireID] = resolveProxyForCorneringTire(roundNum, tireID, rimWidth, inventory)
if roundNum == 9 && contains(tireID, "R20")
    proxyRound = 9;
    rimStr = ternaryStr(rimWidth == 6, "6 inch rim", "7 inch rim");
    mask = inventory.Round == 9 & contains(inventory.TireID, "Hoosier 43100") & ...
        contains(inventory.TireID, rimStr);
elseif roundNum == 8 && contains(tireID, "R25B") && contains(tireID, "43075")
    proxyRound = 6;
    rimStr = ternaryStr(rimWidth == 8, "8 inch rim", "7 inch rim");
    mask = inventory.Round == 6 & contains(inventory.TireID, "43105") & ...
        contains(inventory.TireID, rimStr);
elseif roundNum == 8 && contains(tireID, "R25B") && contains(tireID, "43070")
    proxyRound = 6;
    rimStr = ternaryStr(rimWidth == 6, "6 inch rim", "7 inch rim");
    mask = inventory.Round == 6 & contains(inventory.TireID, "43101") & ...
        contains(inventory.TireID, rimStr);
elseif roundNum == 8 && contains(tireID, "LCO")
    proxyRound = 6;
    rimStr = ternaryStr(rimWidth == 6, "6 inch rim", "7 inch rim");
    mask = inventory.Round == 6 & contains(inventory.TireID, "41100") & ...
        contains(inventory.TireID, rimStr);
else
    error("FSAE:TireModel:ProxyResolution", ...
        "No longitudinal proxy rule defined for Round %d '%s'.", roundNum, tireID);
end
candidates = unique(inventory.TireID(mask), "stable");
assert(isscalar(candidates), "FSAE:TireModel:ProxyCandidates", ...
    "Expected 1 proxy candidate for Round %d '%s', found %d.", roundNum, tireID, numel(candidates));
proxyTireID = candidates(1);
end

function value = ternaryStr(cond, a, b)
if cond
    value = a;
else
    value = b;
end
end

function [trainData, validationData, auditRows] = loadSplitRuns(rows, prefix)
rows = sortrows(rows, "RunNumber");
assert(~isempty(rows), "FSAE:TireModel:RunSplit", "No runs available for %s.", prefix);
if height(rows) >= 3
    mainRows = rows(2:end, :);
    trainFiles = mainRows.FilePath(1:end - 1);
    validationFiles = mainRows.FilePath(end);
    [trainData, aTrain] = loadRuns(trainFiles, prefix + "Train");
    [validationData, aVal] = loadRuns(validationFiles, prefix + "Validation");
    auditRows = [aTrain; aVal];
elseif height(rows) == 2
    [combined, auditRows] = loadRuns(rows.FilePath(2), prefix + "Main");
    idx = (1:height(combined))';
    valMask = mod(idx, 5) == 0;
    trainData = combined(~valMask, :);
    validationData = combined(valMask, :);
else
    [combined, auditRows] = loadRuns(rows.FilePath(1), prefix + "Single");
    idx = (1:height(combined))';
    valMask = mod(idx, 5) == 0;
    trainData = combined(~valMask, :);
    validationData = combined(valMask, :);
end
end

function [data, auditRows] = loadRuns(filePaths, partition)
data = table;
auditRows = table;
for index = 1:numel(filePaths)
    run = importTTCData(filePaths(index));
    [accepted, audit] = cleanTTCData(run);
    data = [data; accepted]; %#ok<AGROW>
    reasonSummary = strjoin( ...
        audit.ReasonCounts.Reason(audit.ReasonCounts.Count > 0) + "=" + ...
        string(audit.ReasonCounts.Count(audit.ReasonCounts.Count > 0)), ";");
    warningSummary = strjoin( ...
        audit.WarningCounts.Warning(audit.WarningCounts.Count > 0) + "=" + ...
        string(audit.WarningCounts.Count(audit.WarningCounts.Count > 0)), ";");
    row = table( ...
        string(partition), run.Metadata.FileName, ...
        run.Metadata.TireID, run.Metadata.TestType, ...
        run.Metadata.RunNumber, audit.InputRows, ...
        audit.AcceptedRows, audit.RejectedRows, reasonSummary, ...
        warningSummary, ...
        'VariableNames', [ ...
        "Partition", "FileName", "TireID", "TestType", "RunNumber", ...
        "InputRows", "AcceptedRows", "RejectedRows", "Reasons", "Warnings"]);
    auditRows = [auditRows; row]; %#ok<AGROW>
end
end

function metadata = profileMetadata(roundNum, tireID, isDefault)
rimToken = regexp(tireID, "(\d+)\s*inch rim", "tokens", "once");
assert(~isempty(rimToken), "FSAE:TireModel:RimMetadata", ...
    "Could not parse rim width from '%s'.", tireID);
rimWidth = str2double(rimToken{1});
compound = inferCompound(tireID);
shortTag = buildShortTireTag(tireID);
name = sprintf("Round%d_%s_Rim%d", roundNum, shortTag, rimWidth);
metadata = struct( ...
    Name = name, ...
    TireID = tireID, ...
    TTCRound = uint8(roundNum), ...
    Compound = compound, ...
    RimWidthIn = rimWidth, ...
    VehicleSelectionConfirmed = isDefault);
end

function compound = inferCompound(tireID)
tokens = ["R25B", "R20", "LCO", "ZTD1", "D0571", "D2704", "4914", "43329"];
for token = tokens
    if contains(tireID, token, IgnoreCase = true)
        compound = token;
        return
    end
end
compound = "Unknown";
end

function tag = buildShortTireTag(tireID)
itemToken = regexp(tireID, "(?:Item\s+)?(\d{5})", "tokens", "once");
compound = inferCompound(tireID);
if contains(tireID, "Hoosier", IgnoreCase = true) && ~isempty(itemToken)
    tag = itemToken{1} + "_" + compound;
elseif contains(tireID, "Goodyear", IgnoreCase = true)
    tag = "Goodyear_" + compound;
elseif contains(tireID, "Continental", IgnoreCase = true)
    tag = "Continental_" + compound;
elseif contains(tireID, "MRF", IgnoreCase = true)
    tag = "MRF_" + compound;
else
    base = regexprep(tireID, ",.*$", "");
    base = regexprep(base, "[^A-Za-z0-9]+", "_");
    tag = regexprep(base, "^_+|_+$", "");
end
end

function writeTireReport(reportPath, database, allMetrics, plotFiles)
lines = [ ...
    "# TTC 多轮次轮胎模型数据库报告"; ...
    ""; ...
    sprintf("生成时间：%s | 版本：%s | 档案总数：%d", ...
        database.GeneratedAt, database.Version, numel(database.Profiles)); ...
    ""; ...
    "| # | 档案名称 | 轮次 | 轮胎型号 | 轮辋 (in) | 滚动半径 (m) | 侧向 R² (Val) | 纵向 R² (Val) | 数据范围 |"; ...
    "| --- | --- | --- | --- | --- | --- | --- | --- | --- |"];

for k = 1:numel(database.Profiles)
    p = database.Profiles(k);
    latVal = pickMetricR2(allMetrics, p.Name, "Fy", "Validation", ["TargetCorner", "TargetLateral"]);
    lonVal = pickMetricR2(allMetrics, p.Name, "Fx", "Validation", ["TargetDriveCombined", "ProxyDriveCombined"]);
    radius = NaN;
    if isfield(p.Reference, "EffectiveRadiusM")
        radius = p.Reference.EffectiveRadiusM;
    end
    lines(end + 1, 1) = sprintf("| %d | `%s` | R%d | %s | %.0f | %.3f | %.4f | %.4f | %s |", ...
        k, p.Name, p.TTCRound, p.TireID, p.RimWidthIn, radius, latVal, lonVal, p.TargetDataScope); %#ok<AGROW>
end

if ~isempty(plotFiles)
    lines(end + 1, 1) = "";
    lines(end + 1, 1) = sprintf("已生成对比图文件数：%d", numel(plotFiles));
end

fid = fopen(reportPath, "w", "n", "UTF-8");
assert(fid > 0, "FSAE:TireModel:ReportWrite", "Cannot write report: %s", reportPath);
cleanup = onCleanup(@() fclose(fid));
fprintf(fid, "%s\n", lines);
end

function r2 = pickMetricR2(allMetrics, profileName, channel, partition, scopes)
mask = allMetrics.Profile == profileName & allMetrics.Channel == channel & ...
    allMetrics.Partition == partition & ismember(allMetrics.Scope, scopes);
rows = allMetrics(mask, :);
if isempty(rows)
    r2 = NaN;
else
    r2 = rows.R2(1);
end
end

function profile = emptyProfile()
profile = struct( ...
    Name = "", TireID = "", TTCRound = uint8(0), Compound = "", ...
    RimWidthIn = NaN, ModelClass = "", TargetDataScope = "", ...
    LongitudinalDataScope = "", CombinedDataScope = "", ...
    ProxyTireID = "", VehicleSelectionConfirmed = false, ...
    InputPressurePa = NaN, UseRuntimePressure = false, ...
    Reference = struct, Lateral = struct, Longitudinal = struct, ...
    Combined = struct, Map = struct, Validity = struct);
end

function createFolder(path)
if ~isfolder(path)
    mkdir(path);
end
end

function root = defaultProjectRoot()
root = string(fileparts(fileparts(fileparts(mfilename("fullpath")))));
end
