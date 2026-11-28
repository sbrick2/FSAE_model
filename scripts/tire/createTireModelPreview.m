function preview = createTireModelPreview(profile, model, relaxation, options)
%CREATETIREMODELPREVIEW 固定工况轮胎特性及一阶有效滑移响应预览。
%   松弛曲线是恒定载荷、速度下从零滑移到 kappa=0.1、alpha=3 deg
%   的阶跃响应；整车仿真仍由 TireMF62Relaxation 模型积分状态。
arguments
    profile (1, 1) struct
    model (1, 1) string {mustBeMember(model, ["mf62", "mf62_relaxation", "ttc_map"])}
    relaxation (1, 1) struct
    options.Curve (1, 1) string {mustBeMember(options.Curve, ...
        ["longitudinal", "lateral", "combined", "relaxation"])} = "lateral"
    options.NormalLoadN (1, 1) double {mustBeFinite, mustBeNonnegative} = 667
    options.CamberDeg (1, 1) double {mustBeFinite} = 0
    options.RoadGripScale (1, 1) double {mustBeFinite, mustBeNonnegative} = 1
    options.RoadMuLimit (1, 1) double {mustBeNonnegative} = Inf
    options.TransportSpeedMps (1, 1) double {mustBeFinite} = 10
end

count = 121;
zero = zeros(count, 1);
preview = struct("X", [], "Y", [], "Labels", strings(0, 1), ...
    "XLabel", "", "Title", "", "Note", "", "OutOfDomainPercent", 0);
if model == "ttc_map"
    points = profile.Map.Points;
    if options.Curve == "relaxation"
        error("FSAE:TirePreview:NoMapTransient", ...
            "TTC Map 是稳态数据映射，不能生成松弛响应。请选择 MF62 松弛模型。");
    end
    if any(options.Curve == ["longitudinal", "combined"]) && ...
            ~any(abs(points(:, 1)) > 1e-6)
        error("FSAE:TirePreview:NoLongitudinalData", ...
            "当前 TTC Map 仅有侧向数据，不能生成纵向或联合滑移曲线。");
    end
    if options.Curve == "combined" && ...
            ~any(abs(points(:, 1)) > 1e-6 & abs(points(:, 2)) > 1e-6)
        error("FSAE:TirePreview:NoCombinedData", ...
            "当前 TTC Map 缺少联合滑移数据。请选择侧向曲线或 MF62 模型。");
    end
end

switch options.Curve
    case "longitudinal"
        kappa = linspace(-0.25, 0.25, count)';
        alpha = zero;
        preview.X = kappa;
        preview.XLabel = "滑移率 kappa / 1";
        preview.Title = "纯纵向特性";
        preview.Labels = "Fx";
    case "lateral"
        angleRange = [-15, 15];
        if model == "ttc_map"
            angleRange = rad2deg([profile.Map.LowerBound(2), profile.Map.UpperBound(2)]);
        end
        preview.X = linspace(angleRange(1), angleRange(2), count)';
        kappa = zero;
        alpha = deg2rad(preview.X);
        preview.XLabel = "侧偏角 alpha / deg";
        preview.Title = "纯侧向特性";
        preview.Labels = "Fy";
    case "combined"
        kappa = linspace(-0.25, 0.25, count)';
        alpha = zero + deg2rad(3);
        preview.X = kappa;
        preview.XLabel = "滑移率 kappa / 1";
        preview.Title = "联合滑移：固定侧偏角 3 deg";
        preview.Labels = ["Fx", "Fy"];
    case "relaxation"
        assert(all(isfield(relaxation, ...
            ["NormalLoadN", "SigmaXM", "SigmaYM", "MinimumSpeedMps"])), ...
            "FSAE:TirePreview:MissingRelaxation", "当前字典未安装松弛参数。");
        loadN = min(max(options.NormalLoadN, relaxation.NormalLoadN(1)), ...
            relaxation.NormalLoadN(end));
        sigmaX = interp1(relaxation.NormalLoadN, relaxation.SigmaXM, loadN);
        sigmaY = interp1(relaxation.NormalLoadN, relaxation.SigmaYM, loadN);
        speed = max(abs(options.TransportSpeedMps), relaxation.MinimumSpeedMps);
        time = linspace(0, max(0.5, 6 * max(sigmaX, sigmaY) / speed), count)';
        kappa = 0.1 * (1 - exp(-time * speed / sigmaX));
        alpha = deg2rad(3) * (1 - exp(-time * speed / sigmaY));
        if model == "mf62"
            kappa(:) = 0.1;
            alpha(:) = deg2rad(3);
        end
        preview.X = time;
        preview.XLabel = "时间 / s";
        preview.Title = "固定工况阶跃响应：kappa 0→0.1，alpha 0→3 deg";
        preview.Labels = ["Fx", "Fy", "Fx 稳态", "Fy 稳态"];
        preview.Note = sprintf( ...
            'sigma_x = %.4f m，sigma_y = %.4f m；有效输运速度 %.2f m/s。', ...
            sigmaX, sigmaY, speed);
end

camber = zero + deg2rad(options.CamberDeg);
normalLoad = zero + options.NormalLoadN;
if model == "ttc_map"
    [fx, fy, ~, ~, outside] = evaluateTTCMap(kappa, alpha, camber, ...
        normalLoad, options.RoadGripScale, options.RoadMuLimit, profile);
    preview.OutOfDomainPercent = 100 * mean(outside);
    preview.Note = sprintf('TTC 查询超出数据域：%.1f%%；超域输入按现有映射取边界值。', ...
        preview.OutOfDomainPercent);
else
    [fx, fy] = evaluateTireMF62(kappa, alpha, camber, normalLoad, ...
        options.RoadGripScale, options.RoadMuLimit, profile);
end
switch options.Curve
    case "longitudinal"
        preview.Y = fx;
    case "lateral"
        preview.Y = fy;
    case "combined"
        preview.Y = [fx, fy];
    case "relaxation"
        [steadyX, steadyY] = evaluateTireMF62(zero + 0.1, zero + deg2rad(3), ...
            camber, normalLoad, options.RoadGripScale, options.RoadMuLimit, profile);
        preview.Y = [fx, fy, steadyX, steadyY];
end
if model == "mf62_relaxation" && options.Curve ~= "relaxation"
    preview.Note = "松弛模型的稳态极限与 MF62 一致；在“松弛阶跃响应”中查看瞬态。";
end
end
