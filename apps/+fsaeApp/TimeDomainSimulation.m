classdef (Hidden, Sealed) TimeDomainSimulation
    %TIMEDOMAINSIMULATION 时域仿真配置、运行进度与忙碌状态。
    % 内部模块：由 FSAESimulationApp 保存状态并提供公开接口。

    methods (Static)
        function cfg = buildRunConfig(app)
            %BUILDRUNCONFIG 将界面选择转换为完整圈速配置。
            cfg = createLapSimulationConfig();
            cfg.Track.Name = lower(string(app.EventDropDown.Value));
            cfg.Track.NumberOfLaps = round(app.LapsField.Value);
            cfg.Track.SampleDistance = app.SampleDistanceField.Value;
            cfg.Vehicle.DynamicsModel = string(app.DynamicsDropDown.Value);
            cfg.Vehicle.TireModel = lower(string(app.TireDropDown.Value));
            cfg.Vehicle.UseSuspensionKinematics = logical(app.SuspensionKinematicsCheckBox.Value);
            cfg.Driver.Model = lower(string(app.DriverDropDown.Value));
            if cfg.Track.Name == "braking"
                cfg.Driver.Model = "braking_test";
                cfg.Simulation.FinishCheckPeriod = 0.1;
            end
            cfg.Driver.EnableRegen = logical(app.RegenCheckBox.Value);
            cfg.Driver.EnableTC = logical(app.TractionControlCheckBox.Value);
            cfg.Driver.EnableTV = logical(app.TorqueVectoringCheckBox.Value);
            cfg.Driver = resolveDriverControlSwitches(cfg.Driver);
            cfg.Simulation.SolverProfile = lower( ...
                string(app.SolverDropDown.Value));
            cfg.Simulation.StopTime = app.StopTimeField.Value;
            cfg.Visualization.Enabled = false;
            cfg.Output.RunName = string(app.RunNameField.Value);
            cfg.Output.SaveFinalTrackView = ...
                logical(app.SaveFigureCheckBox.Value);

        end

        function synchronizeConfiguration(app, ~)
            eventName = string(app.EventDropDown.Value);
            if eventName == "braking"
                app.DriverDropDown.ItemsData = {};
                app.DriverDropDown.Items = {'全力加速 / 制动'};
                app.DriverDropDown.ItemsData = {'braking_test'};
                app.DriverDropDown.Value = 'braking_test';
                app.DriverDropDown.Enable = 'off';
                if ~any(string(app.TireDropDown.Value) == ["mf62","mf62_relaxation"])
                    app.TireDropDown.Value = 'mf62';
                end
                app.TireDropDown.Items = {'mf62','mf62_relaxation'};
                app.TireDropDown.Enable = 'on';
            else
                if isequal(app.DriverDropDown.ItemsData, {'braking_test'})
                    app.DriverDropDown.ItemsData = {};
                    app.DriverDropDown.Items = {'NMPC', 'LTV-MPC', 'Stanley-PI'};
                    app.DriverDropDown.ItemsData = {'adaptive_autocross', 'ltv_mpc', 'reference_speed'};
                    app.DriverDropDown.Value = 'adaptive_autocross';
                end
                app.DriverDropDown.Enable = 'on';
                app.TireDropDown.Items = {'mf62','mf62_relaxation','ttc_map'};
                app.TireDropDown.Enable = 'on';
            end
            if eventName == "endurance"
                app.LapsField.Enable = "on";
            else
                app.LapsField.Value = 1;
                app.LapsField.Enable = "off";
            end
            if strcmpi(eventName, "FSG2026") && app.StopTimeField.Value < 180
                app.StopTimeField.Value = 180;
            end
            driverModel = string(app.DriverDropDown.Value);
            switch driverModel
                case "adaptive_autocross"
                    description = "NMPC：非线性模型预测控制" + newline + ...
                        "Nonlinear Model Predictive Control" + newline + ...
                        "先规划最短时间路线，再根据车辆状态联合优化转向、四轮电机扭矩与液压制动。";
                case "ltv_mpc"
                    description = "LTV-MPC：线性时变模型预测控制" + newline + ...
                        "Linear Time-Varying Model Predictive Control" + newline + ...
                        "车辆模型随工况变化，联合优化转向与加速度，跟踪赛道路径和规划速度。";
                case "reference_speed"
                    description = "Stanley-PI：路径跟踪与比例积分速度控制" + newline + ...
                        "Stanley + Proportional-Integral" + newline + ...
                        "Stanley 根据路径偏差控制转向；PI 根据速度误差调节加速与制动。";
                case "braking_test"
                    description = "全力加速 / 制动：直线制动测试" + newline + ...
                        "先全力加速至目标车速，再全力制动至停车，测量制动距离与时间。";
            end
            app.DriverDescriptionLabel.Text = description;
            app.DriverDropDown.Tooltip = description;
            app.TractionControlCheckBox.Enable = driverModel ~= "reference_speed";
            app.TorqueVectoringCheckBox.Enable = ...
                any(driverModel == ["adaptive_autocross", "reference_speed"]);
            app.TractionControlCheckBox.Tooltip = ...
                '抑制驱动轮过度滑转。Stanley-PI 当前控制器不包含 TC。';
            app.TorqueVectoringCheckBox.Tooltip = ...
                '允许左右轮差动扭矩。LTV-MPC 和直线制动驾驶员当前不产生差动扭矩。';
            if ~isempty(app.TireModelApp) && isvalid(app.TireModelApp)
                app.TireModelApp.setModel(string(app.TireDropDown.Value));
            end
        end

        function runSimulation(app)
            if app.IsRunning
                return
            end

            try
                cfg = app.buildRunConfig();
            catch exception
                uialert(app.UIFigure, exception.message, "配置无效");
                return
            end

            app.IsRunning = true;
            busyCleanup = onCleanup(@() fsaeApp.TimeDomainSimulation.endBusyRun(app, false));
            app.LastSimulationStep = 0;
            fsaeApp.TimeDomainSimulation.setBusyState(app, true);
            app.StatusLabel.Text = '正在启动圈速仿真…';
            fsaeApp.ResultSupport.appendLog(app, "开始运行：" + cfg.Track.Name + ", " + ...
                cfg.Vehicle.DynamicsModel + ", " + cfg.Driver.Model);
            drawnow;

            if strlength(strtrim(cfg.Output.RunName)) == 0
                cfg.Output.RunName = "gui";
            end
            FSAE_GUI_RUN_CONFIG = cfg; %#ok<NASGU>
            FSAE_GUI_PROGRESS_FCN = @(step, message) ...
                fsaeApp.TimeDomainSimulation.reportSimulationStep(app, step, message); %#ok<NASGU>
            output = struct;
            result = struct;
            scriptPath = fullfile(app.ProjectRoot, "simulation", ...
                "time_domain_closed_loop", "simulation", ...
                "runLapSimulation.m");
            try
                run(scriptPath);
                if ~isvalid(app) || ~isgraphics(app.UIFigure), return; end
                app.refreshResults();
                if isfield(output, "ResultFile") && ...
                        strlength(string(output.ResultFile)) > 0
                    app.loadResult(output.ResultFile);
                elseif isfield(result, "Meta") && ...
                        isfield(result.Meta, "ResultFile")
                    app.loadResult(result.Meta.ResultFile);
                end
                app.TabGroup.SelectedTab = app.TrackTab;
                fsaeApp.ResultSupport.appendLog(app, "仿真完成。");
            catch exception
                if isvalid(app) && isgraphics(app.UIFigure)
                    app.StatusLabel.Text = char("仿真失败：" + ...
                        string(exception.message));
                    fsaeApp.ResultSupport.appendLog(app, "仿真失败：" + string(exception.message));
                    uialert(app.UIFigure, exception.message, "圈速仿真失败");
                end
            end
        end

        function endBusyRun(app, isQuasi)
            if ~isvalid(app)
                return
            end
            app.IsRunning = false;
            if ~isempty(app.UIFigure) && isgraphics(app.UIFigure)
                if isQuasi
                    fsaeApp.QuasiStaticSimulation.setQuasiStaticBusyState(app, false);
                else
                    fsaeApp.TimeDomainSimulation.setBusyState(app, false);
                end
            end
        end

        function reportSimulationStep(app, step, message)
            if ~isvalid(app) || isempty(app.UIFigure) || ~isgraphics(app.UIFigure)
                return
            end
            textValue = sprintf('步骤 %d/8：%s', step, string(message));
            app.StatusLabel.Text = char(textValue);
            if step ~= app.LastSimulationStep
                app.LastSimulationStep = step;
                fsaeApp.ResultSupport.appendLog(app, textValue);
                drawnow;
            else
                drawnow limitrate;
            end
        end

        function setBusyState(app, isBusy)
            if ~isvalid(app) || isempty(app.UIFigure) || ~isgraphics(app.UIFigure)
                return
            end
            if isBusy
                state = "off";
            else
                state = "on";
            end
            controlTypes = ["uibutton", "uidropdown", "uieditfield", ...
                "uicheckbox", "uitable"];
            for controlType = controlTypes
                controls = findall(app.UIFigure, "Type", controlType);
                for control = reshape(controls, 1, [])
                    control.Enable = state;
                end
            end
            if ~isBusy
                fsaeApp.TimeDomainSimulation.synchronizeConfiguration(app, "idle");
                hasParamChanges = ~isempty(app.buildVehicleParameterChanges());
                if ~isempty(app.VehicleParameterSaveButton) && ...
                        isgraphics(app.VehicleParameterSaveButton)
                    app.VehicleParameterSaveButton.Enable = matlab.lang.OnOffSwitchState(hasParamChanges);
                end
                if ~isempty(app.VehicleParameterRevertButton) && ...
                        isgraphics(app.VehicleParameterRevertButton)
                    app.VehicleParameterRevertButton.Enable = matlab.lang.OnOffSwitchState(hasParamChanges);
                end
            end
        end
    end
end
