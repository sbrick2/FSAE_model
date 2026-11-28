function [in, selection, parameters, scenario] = createLapSimulationInput(scenario, parameters, cfg)
%CREATELAPSIMULATIONINPUT 创建可选择 7DOF/10DOF 的闭环仿真输入。
%   IN = CREATELAPSIMULATIONINPUT(SCENARIO, PARAMETERS, CFG) 在现有
%   createPathTrackingSimulationInput 的基础上设置成对的控制器/车辆顶层模型、赛道、
%   环境、车辆参数、轮胎模型和停止时间。
%   adaptive_autocross 使用 MechanicalControlVehicleController，同时保持
%   7DOF/10DOF Plant 的控制接口一致。长度单位 m，时间单位 s，速度单位 m/s。
%
%   自适应模式先求解或复用最小时间规划，再配置 Simulink.SimulationInput。
%   该函数不启动闭环仿真；仿真由
%   runLapSimulation.m 通过 simulation(IN) 或 sim(IN) 启动。
%   四轮轮胎选择和执行器向量顺序固定为 [FL, FR, RL, RR]。
%   第三个输出返回实际写入 SimulationInput 的有效参数（含松弛长度倍率），
%   用于运行快照与结果复现。

arguments
    scenario (1, 1) struct
    parameters (1, 1) struct
    cfg (1, 1) struct
end

projectRoot = string(fileparts(fileparts(fileparts(mfilename("fullpath")))));
cfg.Driver = resolveDriverControlSwitches(cfg.Driver);
parameters = resolveTireRuntimeParameters(parameters, cfg);
if isfield(scenario, "InitialState") && isstruct(scenario.InitialState) && ...
        isfield(scenario.InitialState, "Ux") && isfield(scenario.InitialState, "WheelSpeed") && ...
        isfield(parameters, "Tire") && isfield(parameters.Tire, "EffectiveRadius")
    effRadius = double(parameters.Tire.EffectiveRadius.Value);
    ux0 = double(scenario.InitialState.Ux);
    ws0 = double(scenario.InitialState.WheelSpeed(:));
    if isfinite(effRadius) && effRadius > 0 && isfinite(ux0) && ux0 >= 0 && ...
            numel(ws0) == 4 && max(abs(ws0 - ws0(1))) < 1e-9
        scenario.InitialState.WheelSpeed = (ux0 / effRadius) * ones(size(scenario.InitialState.WheelSpeed));
    end
end
addpath(fullfile(projectRoot,"suspension_geometry"));
parameters = applySuspensionKinematicsConfig(parameters,cfg);
[selection, driverModel] = resolveLapModelSelection(cfg);
if driverModel == "adaptive_autocross"
    [scenario, parameters] = prepareMechanicalDriverScenario(scenario, parameters, cfg);
end
modelName = selection.TopModel;
modelPath = fullfile(projectRoot, "models", "top", modelName + ".slx");
assert(isfile(modelPath), "FSAE:Lap:MissingTopModel", ...
    "所选顶层闭环模型不存在：%s。", modelPath);
assertTopModelReferences(modelName, modelPath, selection.DriverModel, ...
    selection.ControllerModel);

modelMode = mapTireModel(cfg.Vehicle.TireModel);
tireSelection = struct( ...
    "ModelMode", uint8(modelMode), ...
    "ModelModeMeaning", "0=TireSimple, 1=TireMF62, 2=TireTTCMap, 3=TireMF62Relaxation");

in = createPathTrackingSimulationInput(scenario, parameters, ...
    ModelName = modelName, TireSelection = tireSelection);
if driverModel == "braking_test"
    driverConfig = createBrakingTestDriverConfig(parameters, ...
        scenario.Environment, cfg.Driver, scenario.Braking);
    in = in.setVariable("BrakingDriverConfig", driverConfig, Workspace = selection.DriverModel);
    in = in.setVariable("BrakingControlSampleTime", driverConfig.ControlSampleTime, ...
        Workspace = selection.DriverModel);
    in = setMechanicalControlVariables(in, cfg, driverConfig.Prediction);
elseif driverModel == "ltv_mpc"
    driverConfig = createLTVMPCDriverConfig(cfg.Driver, parameters, ...
        scenario.Environment, double(scenario.Track.SampleDistance));
    driverConfig.NumberOfLaps = double(scenario.NumberOfLaps);
    in = in.setVariable("LTVDriverConfig", driverConfig, Workspace = "LTVMPCPathTrackingDriver");
    in = in.setVariable("LTVControlSampleTime", driverConfig.ControlSampleTime, Workspace = "LTVMPCPathTrackingDriver");
    in = setMechanicalControlVariables(in, cfg, driverConfig.Prediction);
elseif driverModel == "adaptive_autocross"
    [in, prediction] = setAdaptiveDriverVariables(in, scenario, parameters, cfg.Driver);
    in = setMechanicalControlVariables(in, cfg, prediction);
else
    in = applyReferenceDriverConfiguration( ...
        in, cfg.Driver, scenario, modelName);
end
if cfg.Simulation.SignalLogging
    signalLogging = "on";
else
    signalLogging = "off";
end
in = in.setModelParameter( ...
    SignalLogging = signalLogging, ...
    Decimation = string(cfg.Simulation.OutputDecimation));
if cfg.Simulation.SolverProfile == "fast"
    in = in.setModelParameter(RelTol = "1e-2");
else
    in = in.setModelParameter(RelTol = "1e-3");
end
if isfinite(cfg.Simulation.StopTime)
    in = in.setModelParameter(StopTime = string(cfg.Simulation.StopTime));
end
in = in.setModelParameter(EnablePacing = "off");
end

function assertTopModelReferences(modelName, modelPath, expectedDriver, ...
        expectedController)
load_system(modelPath);
modelReferences = find_system(modelName, ...
    "SearchDepth", 1, "BlockType", "ModelReference");
referencedModels = strings(size(modelReferences));
for index = 1:numel(modelReferences)
    referencedModels(index) = string(get_param( ...
        modelReferences{index}, "ModelName"));
end
assert(any(referencedModels == expectedDriver), ...
    "FSAE:Lap:WrongTopDriver", ...
    "Top model %s does not reference required driver %s.", ...
    modelName, expectedDriver);
assert(any(referencedModels == expectedController), ...
    "FSAE:Lap:WrongTopController", ...
    "Top model %s does not reference required controller %s.", ...
    modelName, expectedController);
end

function [in, prediction] = setAdaptiveDriverVariables(in, scenario, parameters, driver)
driverConfig = createMechanicalActuatorDriverConfig(driver, parameters, ...
    scenario.Environment, double(scenario.Track.SampleDistance),scenario.MechanicalMinimumTimePlan);
prediction = driverConfig.Prediction;
in = in.setVariable("AADDriverConfig", driverConfig, ...
    Workspace = "AdaptiveAutocrossDriver");
in = in.setVariable("AADControlSampleTime", driverConfig.ControlSampleTime, ...
    Workspace = "AdaptiveAutocrossDriver");
end

function in = setMechanicalControlVariables(in, cfg, prediction)
controlSampleTime = 0.005;
assert(any(lower(string(cfg.Vehicle.TireModel)) == ["mf62","mf62_relaxation"]), ...
    "FSAE:AdaptiveControl:TireCapacity", ...
    "Adaptive control requires MF62 longitudinal and lateral tire capacity.");
in = in.setVariable("MechanicalControlConfig", ...
    struct('Prediction',prediction,'ControlSampleTime',controlSampleTime), ...
    Workspace="MechanicalControlVehicleController");
end

function modelMode = mapTireModel(tireModel)
tireModel = lower(string(tireModel));
validModels = ["simple", "mf62", "ttc_map", "mf62_relaxation"];
index = find(tireModel == validModels, 1);
if isempty(index)
    error("FSAE:Lap:InvalidTireModel", ...
        "Vehicle.TireModel 收到 '%s'，允许值为：simple、mf62、ttc_map、mf62_relaxation。", ...
        tireModel);
end
modelMode = index - 1;
end
