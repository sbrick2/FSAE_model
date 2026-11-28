function plotTireCharacteristicChart(ax, result, chartKey)
%PLOTTIRICHARACTERISTICCHART 将 evaluateTireModelCharacteristics 的指定特性图绘制到坐标轴。
%   同时兼容 APP 内嵌 uiaxes 与独立 figure 中的普通 axes。

arguments
    ax (1, 1)
    result (1, 1) struct
    chartKey (1, 1) string
end

colorbar(ax, "off");
legend(ax, "off");
cla(ax, "reset");

loadLabels = compose("Fz = %.0f N", result.NormalLoadsN);

switch chartKey
    case "pure_longitudinal"
        plotCurveMatrix(ax, result.Kappa, result.PureLongitudinal.Fx, loadLabels);
        xlabel(ax, "滑移率 kappa / 1");
        ylabel(ax, "纵向力 Fx / N");
        title(ax, sprintf("纯纵向特性（外倾 %g deg）", result.CamberDeg));

    case "pure_lateral"
        plotCurveMatrix(ax, result.AlphaDeg, result.PureLateral.Fy, loadLabels);
        xlabel(ax, "侧偏角 alpha / deg");
        ylabel(ax, "侧向力 Fy / N");
        title(ax, sprintf("纯侧向特性（外倾 %g deg）", result.CamberDeg));

    case "longitudinal_load_sensitivity"
        plotCurveMatrix(ax, result.Kappa, result.PureLongitudinal.MuX, loadLabels);
        xlabel(ax, "滑移率 kappa / 1");
        ylabel(ax, "纵向附着系数 Fx / Fz");
        title(ax, "纵向载荷敏感性");

    case "lateral_load_sensitivity"
        plotCurveMatrix(ax, result.AlphaDeg, result.PureLateral.MuY, loadLabels);
        xlabel(ax, "侧偏角 alpha / deg");
        ylabel(ax, "侧向附着系数 Fy / Fz");
        title(ax, "侧向载荷敏感性");

    case "camber_influence"
        plotCurveMatrix(ax, result.AlphaDeg, result.CamberSweep.Fy, ...
            compose("外倾 = %g deg", result.CamberSweep.AnglesDeg));
        xlabel(ax, "侧偏角 alpha / deg");
        ylabel(ax, "侧向力 Fy / N");
        title(ax, sprintf("外倾角影响（Fz = %.0f N）", result.CamberSweep.LoadN));

    case "peak_friction_load"
        t = result.Characteristics;
        validX = isfinite(t.NormalLoad_N) & isfinite(t.PeakMuX);
        validY = isfinite(t.NormalLoad_N) & isfinite(t.PeakMuY);
        if ~any(validX) && ~any(validY)
            showEmptyNotice(ax, "零载荷下无有效峰值附着系数", "峰值附着系数-载荷关系");
            return
        end
        hold(ax, "on");
        handles = gobjects(0);
        labels = strings(0);
        if any(validX)
            handles(end + 1, 1) = plot(ax, t.NormalLoad_N(validX), t.PeakMuX(validX), ...
                "o-", LineWidth = 1.4, MarkerFaceColor = "auto");
            labels(end + 1) = "峰值 |Fx| / Fz";
        end
        if any(validY)
            handles(end + 1, 1) = plot(ax, t.NormalLoad_N(validY), t.PeakMuY(validY), ...
                "s-", LineWidth = 1.4, MarkerFaceColor = "auto");
            labels(end + 1) = "峰值 |Fy| / Fz";
        end
        hold(ax, "off");
        grid(ax, "on");
        if ~isempty(handles)
            legend(ax, handles, labels, Location = "best");
        end
        xlabel(ax, "垂向载荷 Fz / N");
        ylabel(ax, "峰值附着系数 / 1");
        title(ax, "峰值附着系数随载荷变化");

    case "peak_lateral_friction"
        t = result.Characteristics;
        validY = isfinite(t.NormalLoad_N) & isfinite(t.PeakMuY);
        if ~any(validY)
            showEmptyNotice(ax, "零载荷下无有效峰值侧向附着系数", "峰值侧向附着-载荷关系");
            return
        end
        plot(ax, t.NormalLoad_N(validY), t.PeakMuY(validY), ...
            "o-", LineWidth = 1.4, MarkerFaceColor = "auto");
        grid(ax, "on");
        xlabel(ax, "垂向载荷 Fz / N");
        ylabel(ax, "峰值侧向附着系数 |Fy| / Fz");
        title(ax, "峰值侧向附着系数随载荷变化");

    case "combined_longitudinal"
        ck = result.CombinedKappa;
        nonnegative = ck.AnglesDeg >= 0;
        if ~any(nonnegative)
            nonnegative = true(size(ck.AnglesDeg));
        end
        plotCurveMatrix(ax, result.Kappa, ck.Fx(:, nonnegative), ...
            compose("alpha = %g deg", ck.AnglesDeg(nonnegative)));
        xlabel(ax, "滑移率 kappa / 1");
        ylabel(ax, "纵向力 Fx / N");
        title(ax, sprintf("侧偏工况下纵向力（Fz = %.0f N，外倾 %g deg）", ck.LoadN, ck.CamberDeg));

    case "combined_lateral"
        ca = result.CombinedAlpha;
        plotCurveMatrix(ax, result.AlphaDeg, ca.Fy, ...
            compose("kappa = %g", ca.SlipRatios));
        xlabel(ax, "侧偏角 alpha / deg");
        ylabel(ax, "侧向力 Fy / N");
        title(ax, sprintf("纵滑工况下侧向力（Fz = %.0f N，外倾 %g deg）", ca.LoadN, ca.CamberDeg));

    case "force_plane"
        ck = result.CombinedKappa;
        plotCurveMatrix(ax, ck.Fx, ck.Fy, ...
            compose("alpha = %g deg", ck.AnglesDeg));
        axis(ax, "equal");
        xlabel(ax, "纵向力 Fx / N");
        ylabel(ax, "侧向力 Fy / N");
        title(ax, sprintf("Fx-Fy 联合力平面（Fz = %.0f N，外倾 %g deg）", ck.LoadN, ck.CamberDeg));

    case "resultant_contour"
        g = result.CombinedGrid;
        z = g.ForceCoefficient;
        finiteZ = z(isfinite(z));
        if isempty(finiteZ) || (max(finiteZ) - min(finiteZ)) <= 1.0e-12
            showEmptyNotice(ax, "当前工况合力系数为常数或无效，无法绘制等高线图", ...
                sprintf("合力系数云图（Fz = %.0f N）", g.LoadN));
            return
        end
        contourf(ax, g.Kappa, g.AlphaDeg, z, 18, LineStyle = "none");
        grid(ax, "on");
        xlim(ax, result.SlipRatioRange);
        ylim(ax, result.SlipAngleRangeDeg);
        xlabel(ax, "滑移率 kappa / 1");
        ylabel(ax, "侧偏角 alpha / deg");
        title(ax, sprintf("合力系数云图（Fz = %.0f N，外倾 %g deg）", g.LoadN, g.CamberDeg));
        cb = colorbar(ax);
        cb.Label.String = "合力系数 sqrt(Fx^2 + Fy^2) / Fz";

    case "relaxation_step"
        r = result.Relaxation;
        if ~r.Available
            showEmptyNotice(ax, "当前字典未安装松弛参数", "松弛阶跃响应");
            return
        end
        y = [r.Fx, r.Fy, r.FxSteady, r.FySteady];
        labels = ["Fx", "Fy", "Fx 稳态", "Fy 稳态"];
        lines = plot(ax, r.TimeS, y, LineWidth = 1.5);
        for index = 1:numel(lines)
            lines(index).DisplayName = labels(index);
            if index > 2
                lines(index).LineStyle = "--";
            else
                lines(index).LineStyle = "-";
            end
        end
        grid(ax, "on");
        legend(ax, "show", Location = "best");
        xlabel(ax, "时间 / s");
        ylabel(ax, "轮胎力 / N");
        title(ax, sprintf("松弛阶跃响应：kappa 0→0.1，alpha 0→3 deg（Fz = %.0f N，v = %.1f m/s）", ...
            r.LoadN, r.EffectiveSpeedMps));

    case "map_slip_load"
        cov = result.MapCoverage;
        if ~cov.Available
            showEmptyNotice(ax, "当前档案缺少 TTC Map 样本数据", "滑移-载荷样本覆盖");
            return
        end
        scatter(ax, cov.AlphaDeg, cov.NormalLoadN, 10, cov.CamberDeg, "filled", MarkerFaceAlpha = 0.35);
        grid(ax, "on");
        xlabel(ax, "侧偏角 alpha / deg");
        ylabel(ax, "垂向载荷 Fz / N");
        title(ax, "TTC Map 滑移角-载荷覆盖");
        cb = colorbar(ax);
        cb.Label.String = "外倾角 / deg";

    case "map_slip_camber"
        cov = result.MapCoverage;
        if ~cov.Available
            showEmptyNotice(ax, "当前档案缺少 TTC Map 样本数据", "滑移-外倾样本覆盖");
            return
        end
        scatter(ax, cov.AlphaDeg, cov.CamberDeg, 10, cov.PressureKPa, "filled", MarkerFaceAlpha = 0.35);
        grid(ax, "on");
        xlabel(ax, "侧偏角 alpha / deg");
        ylabel(ax, "外倾角 / deg");
        title(ax, "TTC Map 滑移角-外倾角覆盖");
        cb = colorbar(ax);
        cb.Label.String = "胎压 / kPa";

    case "map_lateral_samples"
        cov = result.MapCoverage;
        if ~cov.Available
            showEmptyNotice(ax, "当前档案缺少 TTC Map 样本数据", "侧向力样本覆盖");
            return
        end
        scatter(ax, cov.NormalLoadN, cov.CamberDeg, 10, cov.LateralCoefficient, "filled", MarkerFaceAlpha = 0.35);
        grid(ax, "on");
        xlabel(ax, "垂向载荷 Fz / N");
        ylabel(ax, "外倾角 / deg");
        title(ax, "TTC Map 载荷-外倾角与侧向附着分布");
        cb = colorbar(ax);
        cb.Label.String = "Fy / Fz";

    case "map_force_samples"
        cov = result.MapCoverage;
        if ~cov.Available
            showEmptyNotice(ax, "当前档案缺少 TTC Map 样本数据", "图谱力样本分布");
            return
        end
        scatter(ax, cov.Fx, cov.Fy, 10, cov.NormalLoadN, "filled", MarkerFaceAlpha = 0.35);
        grid(ax, "on");
        axis(ax, "equal");
        xlabel(ax, "图谱力 Fx / N");
        ylabel(ax, "图谱力 Fy / N");
        title(ax, "TTC Map 原始样本力分布");
        cb = colorbar(ax);
        cb.Label.String = "垂向载荷 Fz / N";

    otherwise
        error("FSAE:TirePlot:UnknownChart", "未知的轮胎特性图类型：%s", chartKey);
end
end

function plotCurveMatrix(ax, x, data, labels)
hold(ax, "on");
lineHandles = gobjects(0);
validLabels = strings(0);
for index = 1:size(data, 2)
    if isvector(x)
        xData = x(:);
    else
        xData = x(:, index);
    end
    valid = isfinite(xData) & isfinite(data(:, index));
    if ~any(valid)
        continue
    end
    lineHandles(end + 1, 1) = plot(ax, xData(valid), data(valid, index), LineWidth = 1.4); %#ok<AGROW>
    validLabels(end + 1) = labels(index); %#ok<AGROW>
end
hold(ax, "off");
grid(ax, "on");
if isempty(lineHandles)
    showEmptyNotice(ax, "当前工况无有效域内数据", "");
elseif numel(lineHandles) > 1
    legend(ax, lineHandles, validLabels, Location = "best", Interpreter = "none");
end
end

function showEmptyNotice(ax, messageText, titleText)
axis(ax, "off");
text(ax, 0.5, 0.5, messageText, Units = "normalized", HorizontalAlignment = "center");
if strlength(titleText) > 0
    title(ax, titleText);
end
end
