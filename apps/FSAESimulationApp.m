classdef FSAESimulationApp < handle
    %FSAESIMULATIONAPP FSAE 整车仿真与结果分析图形界面。

    % 控件对外只读；仅下列内部模块可更新控件引用及应用状态。
    properties (SetAccess = { ...
            ?fsaeApp.Layout, ?fsaeApp.VehicleParameters, ...
            ?fsaeApp.QuasiStaticLayout, ?fsaeApp.QuasiStaticSimulation, ...
            ?fsaeApp.QuasiStaticResults, ?fsaeApp.ParameterSweep, ...
            ?fsaeApp.TimeDomainSimulation, ?fsaeApp.TimeDomainResults, ...
            ?fsaeApp.Analysis, ...
            ?fsaeApp.Integrations, ?fsaeApp.ResultSupport})
        UIFigure
        ModuleTabGroup
        QuasiStaticModuleTab
        TimeDomainModuleTab
        VehicleParameterModuleTab
        TireModelTab
        TireModelApp = []
        SuspensionGeometryTab
        SuspensionGeometryApp = []
        SuspensionKinematicsCheckBox
        RaceReplayTab
        RaceReplayApp = []
        RaceReplayResultLabel
        VehicleParameterGroupDropDown
        VehicleParameterSearchField
        VehicleParameterCountLabel
        VehicleParameterTable
        VehicleParameterDetailsArea
        VehicleParameterStatusLabel
        VehicleParameterRefreshButton
        VehicleParameterRevertButton
        VehicleParameterSaveButton
        QuasiEventDropDown
        QuasiGGVFileField
        QuasiGGVBrowseButton
        QuasiGGVGenerateButton
        QuasiOpenLatestGGVButton
        QuasiPassCountField
        QuasiMaximumSpeedField
        QuasiSaveCheckBox
        QuasiRunButton
        QuasiRefreshButton
        QuasiLoadButton
        QuasiStatusLabel
        QuasiResultsTable
        QuasiTrackAxes
        QuasiTrackSummaryTable
        QuasiAnalysisPlotTypeDropDown
        QuasiAnalysisXAxisDropDown
        QuasiAnalysisDropDown
        QuasiAnalysisButton
        QuasiAnalysisTabGroup
        QuasiAnalysisAxes
        QuasiAnalysisSummaryTable
        QuasiAnalysisStatusLabel
        QuasiAnalysisResultADropDown
        QuasiAnalysisResultBDropDown
        QuasiSweepRunButton
        QuasiToolsTab
        QuasiSweepTab
        QuasiSweepEventDropDown
        QuasiSweepModeDropDown
        QuasiSweepParameter1DropDown
        QuasiSweepParameter1StartField
        QuasiSweepParameter1StopField
        QuasiSweepParameter1StepField
        QuasiSweepParameter1UnitLabel
        QuasiSweepParameter1PointCountLabel
        QuasiSweepParameter2DropDown
        QuasiSweepParameter2StartField
        QuasiSweepParameter2StopField
        QuasiSweepParameter2StepField
        QuasiSweepParameter2UnitLabel
        QuasiSweepParameter2PointCountLabel
        QuasiSweepCaseCountLabel
        QuasiSweepResultAxes
        QuasiLogTextArea
        QuasiTabGroup
        QuasiTrackTab
        EventDropDown
        LapsField
        SampleDistanceField
        DynamicsDropDown
        DriverDropDown
        DriverDescriptionLabel
        TireDropDown
        SolverDropDown
        StopTimeField
        RunNameField
        RegenCheckBox
        TractionControlCheckBox
        TorqueVectoringCheckBox
        SaveFigureCheckBox
        RunButton
        RefreshButton
        LoadButton
        BrowseButton
        OpenFolderButton
        OpenAnalysisButton
        DetailedAnalysisButton
        RaceReplayButton
        AnalysisPlotTypeDropDown
        AnalysisXAxisDropDown
        AnalysisDropDown
        AnalysisOutputTabGroup
        AnalysisAxes
        AnalysisSummaryTable
        AnalysisStatusLabel
        AnalysisResultADropDown
        AnalysisResultBDropDown
        StatusLabel
        ResultsTable
        TrackAxes
        TrackSummaryTable
        LogTextArea
        TabGroup
        TrackTab
        ResultsTab
        AnalysisTab
    end

    properties (Access = { ...
            ?fsaeApp.Layout, ?fsaeApp.VehicleParameters, ...
            ?fsaeApp.QuasiStaticLayout, ?fsaeApp.QuasiStaticSimulation, ...
            ?fsaeApp.QuasiStaticResults, ?fsaeApp.ParameterSweep, ...
            ?fsaeApp.TimeDomainSimulation, ?fsaeApp.TimeDomainResults, ...
            ?fsaeApp.Analysis, ...
            ?fsaeApp.Integrations, ?fsaeApp.ResultSupport})
        ProjectRoot (1, 1) string
        ResultFiles (:, 1) string = strings(0, 1)
        SelectedResultIndex (1, 1) double = NaN
        CurrentResult = struct
        CurrentResultFile (1, 1) string = ""
        ComparisonResult = struct
        ComparisonResultFile (1, 1) string = ""
        AnalysisExtraResultFiles (:, 1) string = strings(0, 1)
        ReplayHost
        ReplayPlaceholder
        QuasiResultFiles (:, 1) string = strings(0, 1)
        QuasiSelectedResultIndex (1, 1) double = NaN
        CurrentQuasiResult = struct
        CurrentQuasiResultFile (1, 1) string = ""
        QuasiComparisonResult = struct
        QuasiComparisonResultFile (1, 1) string = ""
        QuasiAnalysisExtraResultFiles (:, 1) string = strings(0, 1)
        QuasiSweepCatalog = table()
        VehicleParameterCatalog = table()
        OriginalVehicleParameterCatalog = table()
        IsRunning (1, 1) logical = false
        LastSimulationStep (1, 1) double = 0
    end

    methods
        function app = FSAESimulationApp(options)
            arguments
                options.ProjectRoot (1, 1) string = ""
                options.Visible (1, 1) string {mustBeMember( ...
                    options.Visible, ["on", "off"])} = "on"
            end

            app.ProjectRoot = app.resolveProjectRoot(options.ProjectRoot);
            app.addProjectPaths();
            fsaeApp.Layout.createComponents(app);
            app.refreshQuasiStaticResults();
            app.refreshResults();
            fsaeApp.TimeDomainSimulation.synchronizeConfiguration(app, "startup");
            fsaeApp.Integrations.restoreTireModelSelection(app);
            fsaeApp.Integrations.refreshSuspensionProfileStatus(app);
            app.UIFigure.Visible = options.Visible;
        end

        function delete(app)
            %DELETE 关闭窗口；即使类被清除导致窗口句柄已失效，也不报错。
            try
                if ~isempty(app.RaceReplayApp) && isvalid(app.RaceReplayApp)
                    delete(app.RaceReplayApp);
                end
                if ~isempty(app.TireModelApp) && isobject(app.TireModelApp) && isvalid(app.TireModelApp)
                    delete(app.TireModelApp);
                end
                figureHandle = app.UIFigure;
                if ~isempty(figureHandle) && isvalid(figureHandle)
                    figureHandle.CloseRequestFcn = [];
                    delete(figureHandle);
                end
            catch
                % 析构阶段不应因失效的 UIFigure 阻止对象清理。
            end
        end

        function cfg = buildRunConfig(app)
            %BUILDRUNCONFIG 将界面选择转换为完整圈速配置。
            cfg = fsaeApp.TimeDomainSimulation.buildRunConfig(app);
        end

        function cfg = buildQuasiStaticConfig(app)
            %BUILDQUASISTATICCONFIG 将准静态界面选择转换为脚本配置。
            cfg = fsaeApp.QuasiStaticSimulation.buildQuasiStaticConfig(app);
        end

        function cfg = buildQuasiStaticSweepConfig(app)
            %BUILDQUASISTATICSWEEPCONFIG 将参数扫描控件转换为脚本配置。
            cfg = fsaeApp.ParameterSweep.buildQuasiStaticSweepConfig(app);
        end

        function files = listResultFiles(app)
            %LISTRESULTFILES 返回结果浏览器当前索引的 MAT 文件。
            files = app.ResultFiles;
        end

        function files = listQuasiStaticResultFiles(app)
            %LISTQUASISTATICRESULTFILES 返回准静态圈速结果索引。
            files = app.QuasiResultFiles;
        end

        function catalog = listQuasiStaticSweepParameterCatalog(app)
            %LISTQUASISTATICSWEEPPARAMETERCATALOG 返回 GUI 可扫描参数目录。
            catalog = fsaeApp.ParameterSweep.listQuasiStaticSweepParameterCatalog(app);
        end

        function catalog = listVehicleParameterCatalog(app)
            %LISTVEHICLEPARAMETERCATALOG 返回车辆参数调整页的完整目录。
            catalog = app.VehicleParameterCatalog;
        end

        function displayQuasiStaticSweepResults(app, results, scanConfig)
            %DISPLAYQUASISTATICSWEEPRESULTS 在 GUI 中显示本次参数扫描结果。
            fsaeApp.ParameterSweep.displayQuasiStaticSweepResults(app, results, scanConfig);
        end

        function changes = buildVehicleParameterChanges(app)
            %BUILDVEHICLEPARAMETERCHANGES 返回已修改且通过校验的参数。
            changes = fsaeApp.VehicleParameters.buildVehicleParameterChanges(app);
        end

        function loadResult(app, filePath)
            %LOADRESULT 加载结果并刷新摘要和轨迹页。
            fsaeApp.TimeDomainResults.loadResult(app, filePath);
        end

        function loadQuasiStaticResult(app, filePath)
            %LOADQUASISTATICRESULT 加载准静态圈速结果并刷新模块。
            fsaeApp.QuasiStaticResults.loadQuasiStaticResult(app, filePath);
        end

        function loadComparisonResult(app, filePath, resultType)
            %LOADCOMPARISONRESULT 独立加载结果 B；空路径恢复单结果分析。
            if nargin < 3
                resultType = "time_domain";
            end
            fsaeApp.Analysis.loadComparisonResult(app, filePath, resultType);
        end

        function refreshResults(app)
            %REFRESHRESULTS 重新扫描已保存的圈速结果。
            fsaeApp.TimeDomainResults.refreshResults(app);
        end

        function refreshQuasiStaticResults(app)
            %REFRESHQUASISTATICRESULTS 重新扫描准静态单次圈速结果。
            fsaeApp.QuasiStaticResults.refreshQuasiStaticResults(app);
        end
    end

    methods (Access = private)
        function addProjectPaths(app)
            folders = [
                fullfile(app.ProjectRoot, "apps")
                fullfile(app.ProjectRoot, "scripts", "ggv")
                fullfile(app.ProjectRoot, "scripts", "initialization")
                fullfile(app.ProjectRoot, "scripts", "lap_time")
                fullfile(app.ProjectRoot, "scripts", "path_tracking")
                fullfile(app.ProjectRoot, "scripts", "reporting")
                fullfile(app.ProjectRoot, "scripts", "replay")
                fullfile(app.ProjectRoot, "scripts", "simulation")
                fullfile(app.ProjectRoot, "suspension_geometry")
                fullfile(app.ProjectRoot, "scripts", "track")
                fullfile(app.ProjectRoot, "scripts", "tire")
                fullfile(app.ProjectRoot, "scripts", "torque_vectoring")
                fullfile(app.ProjectRoot, "scripts", "unified_control")
                fullfile(app.ProjectRoot, "scripts", "vehicle_10dof")
                fullfile(app.ProjectRoot, "simulation", ...
                    "quasi_static", "plotting")
                fullfile(app.ProjectRoot, "simulation", ...
                    "time_domain_closed_loop", "plotting")
                ];
            for folder = reshape(folders, 1, [])
                addpath(folder, "-begin");
            end
        end
    end

    methods (Static, Access = private)
        function root = resolveProjectRoot(requestedRoot)
            root = string(requestedRoot);
            if strlength(root) == 0
                root = string(fileparts(fileparts(mfilename("fullpath"))));
            end
            assert(isfile(fullfile(root, "FSAE_Simulation.prj")), ...
                "FSAE:App:ProjectRoot", ...
                "FSAE 项目文件不存在：%s", root);
        end
    end
end
