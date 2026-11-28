classdef AdaptiveAutocrossRoutingTest < matlab.unittest.TestCase
    %ADAPTIVEAUTOCROSSROUTINGTEST Verify adaptive driver top-model routing.

    properties (TestParameter)
        routingCase = struct( ...
            "sevenDof", struct( ...
                "DynamicsModel", "7DOF", ...
                "TopModel", "FSAE_AdaptiveAutocross_7DOF", ...
                "PlantModel", "VehiclePlant", ...
                "ControllerModel", "MechanicalControlVehicleController"), ...
            "tenDof", struct( ...
                "DynamicsModel", "10DOF", ...
                "TopModel", "FSAE_AdaptiveAutocross_10DOF", ...
                "PlantModel", "VehiclePlant10DOF", ...
                "ControllerModel", "MechanicalControlVehicleController"))
    end

    methods (TestClassSetup)
        function initializeProject(~)
            initProject();
        end
    end

    methods (Test)
        function testAdaptiveDriverRoutesToMatchingPlant(testCase, routingCase)
            cfg = createLapSimulationConfig();
            cfg.Vehicle.DynamicsModel = routingCase.DynamicsModel;
            cfg.Driver.Model = "adaptive_autocross";
            selection = resolveLapModelSelection(cfg);
            testCase.verifyEqual(selection.TopModel, routingCase.TopModel);
            testCase.verifyEqual(selection.DriverModel, "AdaptiveAutocrossDriver");
            testCase.verifyEqual(selection.PlantModel, routingCase.PlantModel);
            testCase.verifyEqual(selection.ControllerModel, routingCase.ControllerModel);
        end

        function testDriverOptimizationAndOutputHaveSeparatePeriods(testCase)
            cfg = createLapSimulationConfig();
            cfg.Track.UseSavedData = false;
            parameters = AdaptiveAutocrossRoutingTest.readParameters();
            scenario = createLapScenario(cfg);
            plan = struct('Accepted',false,'Station',[0,1], ...
                'State',zeros(22,2),'Control',zeros(6,1));
            driver = createMechanicalActuatorDriverConfig(cfg.Driver,parameters, ...
                scenario.Environment,0.1,plan,RequireAccepted=false);
            testCase.verifyEqual(driver.ControlSampleTime,0.01,AbsTol=1e-12);
            testCase.verifyEqual(driver.Prediction.OptimizationSampleTime,0.1,AbsTol=1e-12);
            testCase.verifyEqual(driver.OptimizationTicks,10);
            testCase.verifyFalse(driver.PlanAccepted);
        end

        function testDefaultDriverAndAllocatorSharePhysicalPrediction(testCase)
            load_system('AdaptiveAutocrossDriver');
            cleanupDriver = onCleanup(@() close_system('AdaptiveAutocrossDriver', 0));
            load_system('MechanicalControlVehicleController');
            cleanupController = onCleanup(@() close_system('MechanicalControlVehicleController', 0));
            driverWorkspace=get_param('AdaptiveAutocrossDriver','ModelWorkspace');
            allocatorWorkspace=get_param('MechanicalControlVehicleController','ModelWorkspace');
            driver=getVariable(driverWorkspace,'AADDriverConfig');
            allocator=getVariable(allocatorWorkspace,'MechanicalControlConfig');
            testCase.verifyEqual(driver.Prediction,allocator.Prediction);
            testCase.verifyLessThan(allocator.ControlSampleTime,driver.ControlSampleTime);
        end

        function testAdaptiveTopModelUsesMechanicalController( ...
                testCase, routingCase)
            topModel = routingCase.TopModel;
            load_system(topModel);
            cleanup = onCleanup(@() close_system(topModel, 0));
            references = find_system(topModel, "SearchDepth", 1, ...
                "BlockType", "ModelReference");
            referencedModels = string(get_param(references, "ModelName"));

            testCase.verifyTrue(any(referencedModels == ...
                routingCase.ControllerModel));
            testCase.verifyFalse(any(referencedModels == ...
                "TorqueVectoringVehicleController"));
        end

        function testDriverModelExposesCommandAndDiagnosticBuses(testCase)
            driverModel = "AdaptiveAutocrossDriver";
            load_system(driverModel);
            cleanup = onCleanup(@() close_system(driverModel, 0));

            testCase.verifyEqual(AdaptiveAutocrossRoutingTest.topLevelPortNames( ...
                driverModel, "Inport"), ["TrackData"; "Sensor"; "PowertrainState"]);
            testCase.verifyEqual(AdaptiveAutocrossRoutingTest.topLevelPortNames( ...
                driverModel, "Outport"), ["DriverCommand"; "DriverDebug"]);

            debugBus = AdaptiveAutocrossRoutingTest.readBus("MechanicalDriverDebugBus");
            expectedElements = ["SafeSpeed", "LateralError", ...
                "HeadingError", "BoundaryMargin", "TargetCurvature", ...
                "LimitingCurvature", "LateralUtilization", "ProjectedX", ...
                "ProjectedY", "ResetActive", "StatePreviousIndex", ...
                "StatePreviousReferenceIndex", "StatePreviousSteering", ...
                "StateSpeedIntegrator", "PreviewBrakingDeceleration", ...
                "PreviewBrakingDistance", "PreviewBrakingTargetSpeed", ...
                "PreviewBrakingActive", "PredictionFeasible", "ConstraintViolation", ...
                "SolverExitFlag", "SQPIterations", "FallbackActive", "OptimizationUpdated"];
            testCase.verifyEqual(string({debugBus.Elements.Name}).', ...
                expectedElements.');
        end

        function testDriverResetIsOneShotAndFeedsCoreFourthInput(testCase)
            driverModel = "AdaptiveAutocrossDriver";
            load_system(driverModel);
            cleanup = onCleanup(@() close_system(driverModel, 0));
            resetBlock = driverModel + "/StartOfRunReset";
            coreBlock = driverModel + "/AdaptiveDriverCore";

            testCase.verifyEqual(string(get_param(resetBlock, ...
                "InitialCondition")), "true");
            testCase.verifyEqual(string(get_param(resetBlock, ...
                "SampleTime")), "AADControlSampleTime");
            corePorts = get_param(coreBlock, "PortHandles");
            testCase.verifyGreaterThanOrEqual(numel(corePorts.Inport), 4);
            resetLine = get_param(corePorts.Inport(4), "Line");
            testCase.verifyNotEqual(resetLine, -1);
            sourceHandle = get_param(resetLine, "SrcBlockHandle");
            testCase.verifyEqual(string(get_param(sourceHandle, "Name")), ...
                "StartOfRunReset");
        end

        function testTopModelsExposeDriverDebugAsEighthOutput( ...
                testCase, routingCase)
            topModel = routingCase.TopModel;
            load_system(topModel);
            cleanup = onCleanup(@() close_system(topModel, 0));

            outports = AdaptiveAutocrossRoutingTest.topLevelPorts( ...
                topModel, "Outport");
            testCase.verifyEqual(numel(outports), 8);
            eighthOutport = outports{end};
            testCase.verifyEqual(string(get_param(eighthOutport, "Name")), ...
                "DriverDebug");
            outputPorts = get_param(eighthOutport, "PortHandles");
            outputLine = get_param(outputPorts.Inport, "Line");
            testCase.verifyNotEqual(outputLine, -1);
            sourceHandle = get_param(outputLine, "SrcBlockHandle");
            testCase.verifyEqual(string(get_param(sourceHandle, "Name")), ...
                "AdaptiveAutocrossDriver");
        end

    end

    methods (Test, TestTags = {'Integration'})
        function testCollectedDriverDebugRoundTripsAsBoolean( ...
                testCase, routingCase)
            cfg = createLapSimulationConfig();
            cfg.Vehicle.DynamicsModel = routingCase.DynamicsModel;
            cfg.Driver.Model = "adaptive_autocross";
            cfg.Simulation.StopTime = 0.02;
            cfg.Simulation.SolverProfile = "standard";
            cfg.Simulation.SignalLogging = false;
            scenario = AdaptiveAutocrossRoutingTest.shortScenario(cfg);
            parameters = AdaptiveAutocrossRoutingTest.readParameters();

            in = createLapSimulationInput(scenario, parameters, cfg);
            out = sim(in);
            result = collectLapSimulationResults(out, scenario, cfg);

            expectedOutputs = ["VehicleState"; "PowertrainState"; ...
                "Sensor"; "TrackReference"; "ControllerDebug"; ...
                "DriverCommand"; "ActuatorCommand"; "DriverDebug"];
            expectedFields = ["SafeSpeed"; "LateralError"; ...
                "HeadingError"; "BoundaryMargin"; "TargetCurvature"; ...
                "LimitingCurvature"; "LateralUtilization"; "ProjectedX"; ...
                "ProjectedY"; "ResetActive"; "StatePreviousIndex"; ...
                "StatePreviousReferenceIndex"; "StatePreviousSteering"; ...
                "StateSpeedIntegrator"; "PreviewBrakingDeceleration"; ...
                "PreviewBrakingDistance"; "PreviewBrakingTargetSpeed"; ...
                "PreviewBrakingActive"; "PredictionFeasible"; "ConstraintViolation"; ...
                "SolverExitFlag"; "SQPIterations"; "FallbackActive"; "OptimizationUpdated"];
            testCase.verifyEqual(string(result.SchemaVersion), "1.3");
            testCase.verifyEqual(string( ...
                result.Meta.TopLevelOutputs(:)), expectedOutputs);
            testCase.verifyEqual(string( ...
                fieldnames(result.DriverDebug)), expectedFields);
            testCase.verifyTrue(result.Meta.Valid);

            resetActive = result.DriverDebug.ResetActive(:);
            testCase.verifyTrue(islogical(resetActive));
            testCase.verifyTrue(resetActive(1));
            testCase.verifyTrue(any(~resetActive));
            lastResetTime = double( ...
                result.Time(find(resetActive, 1, "last")));
            testCase.verifyLessThanOrEqual(lastResetTime, ...
                0.01 + max(diff(double(result.Time))) + 1.0e-9);

            filePath = string(tempname) + ".mat";
            save(filePath, "result");
            testCase.addTeardown(@() delete(filePath));
            loaded = loadLapSimulationResult(filePath);
            testCase.verifyEqual(string(loaded.SchemaVersion), "1.3");
            testCase.verifyEqual(loaded.DriverDebug.ResetActive(:), ...
                resetActive);
        end
    end

    methods (Static, Access = private)
        function scenario = shortScenario(cfg)
            cfg.Track.Name = "Acceleration";
            cfg.Track.UseSavedData = false;
            scenario = createLapScenario(cfg);
            s=(0:0.1:12).';
            scenario.Track=makePathTrackingParametricTrack(s,zeros(size(s)), ...
                0.1,4,"MechanicalRoutingShort",false);
            scenario.Track.ReferenceSpeed(:)=15;
            scenario.InitialState.X=0; scenario.InitialState.Y=0;
            scenario.InitialState.Psi=0; scenario.InitialState.Ux=0.01;
            scenario.InitialState.WheelSpeeds(:)=0.05;
        end

        function parameters = readParameters()
            project = currentProject;
            dictionary = Simulink.data.dictionary.open(fullfile( ...
                project.RootFolder, "data", "VehicleData.sldd"));
            cleanup = onCleanup(@() close(dictionary));
            designData = getSection(dictionary, "Design Data");
            groups = ["Vehicle", "Tire", "Aero", "Powertrain", ...
                "Battery", "Brake", "Vehicle10DOFSuspension", ...
                "Vehicle10DOFInitialState"];
            parameters = struct;
            for groupName = groups
                parameters.(groupName) = getValue(getEntry( ...
                    designData, char(groupName)));
            end
            if ~isfield(parameters.Brake, "MaxTotalForce")
                parameters.Brake.MaxTotalForce = Inf;
            end
        end

        function bus = readBus(busName)
            project = currentProject;
            dictionary = Simulink.data.dictionary.open(fullfile( ...
                project.RootFolder, "data", "VehicleData.sldd"));
            cleanup = onCleanup(@() close(dictionary));
            designData = getSection(dictionary, "Design Data");
            bus = getValue(getEntry(designData, char(busName)));
        end

        function names = topLevelPortNames(modelName, blockType)
            ports = AdaptiveAutocrossRoutingTest.topLevelPorts( ...
                modelName, blockType);
            names = string(get_param(ports, "Name"));
        end

        function ports = topLevelPorts(modelName, blockType)
            ports = find_system(modelName, "SearchDepth", 1, ...
                "BlockType", blockType);
            portNumbers = cellfun(@(block) str2double( ...
                get_param(block, "Port")), ports);
            [~, order] = sort(portNumbers);
            ports = ports(order);
        end
    end
end
