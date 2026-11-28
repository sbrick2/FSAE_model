classdef TireControlConsistencyTest < matlab.unittest.TestCase
    methods (TestClassSetup)
        function addPaths(testCase)
            root = fileparts(fileparts(fileparts(mfilename("fullpath"))));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, "scripts", "simulation")));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, "scripts", "tire")));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, "scripts", "reporting")));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, "tests", "helpers")));
        end
    end
    methods (Test)
        function steadyForcesMatchCapturedEvaluator(testCase)
            result = testCase.makeResult("mf62");
            result = deriveTirePredictionDiagnostics(result);
            testCase.verifyTrue(result.Meta.TirePrediction.Available);
            testCase.verifyEqual(result.Metrics.TireSteadyStateFxRMSErrorN, zeros(1, 4), AbsTol = 1e-10);
            testCase.verifyEqual(result.Metrics.TireSteadyStateFyRMSErrorN, zeros(1, 4), AbsTol = 1e-10);
        end
        function transientForceDifferenceIsReportedWithoutFalseFailure(testCase)
            result = testCase.makeResult("mf62_relaxation");
            result.Tire.FxWheel = 0.8 * result.Tire.FxWheel;
            result = deriveTirePredictionDiagnostics(result);
            testCase.verifyTrue(result.Meta.TirePrediction.TransientMismatchExpected);
            testCase.verifyGreaterThan(result.Metrics.TireSteadyStateFxRMSErrorN, zeros(1, 4));
            testCase.verifyTrue(result.Meta.Valid);
        end
        function recordedRoadHistoryOverridesSnapshotDefault(testCase)
            result = testCase.makeResult("mf62");
            result.Environment.RoadGripScale = [1; 0.5; 1];
            result = deriveTirePredictionDiagnostics(result);
            testCase.verifyEqual(result.Tire.SteadyStateFxWheel(2, :), ...
                0.5 * result.Tire.FxWheel(2, :), AbsTol = 1e-10);
        end
        function missingSnapshotDoesNotReadCurrentDictionary(testCase)
            result = testCase.makeResult("mf62");
            result.Meta.Replay.Tire = rmfield(result.Meta.Replay.Tire, "Parameters");
            result = deriveTirePredictionDiagnostics(result);
            testCase.verifyFalse(result.Meta.TirePrediction.Available);
            testCase.verifyFalse(isfield(result.Tire, "SteadyStateFxWheel"));
        end
        function relaxationScaleOverridesAreNonpersistent(testCase)
            parameters = struct("TireMFParameters", ones(29, 1), ...
                "TireRelaxation", struct("SigmaXM", [0.1; 0.2], "SigmaYM", [0.3; 0.4]));
            cfg = struct("Vehicle", struct("TireModel", "mf62_relaxation", ...
                "RelaxationLengthScale", [2, 0.5]));
            effective = resolveTireRuntimeParameters(parameters, cfg, ...
                DictionaryPath = "missing_dictionary.sldd");
            testCase.verifyEqual(effective.TireRelaxation.SigmaXM, 2 * parameters.TireRelaxation.SigmaXM, AbsTol = 1e-12);
            testCase.verifyEqual(effective.TireRelaxation.SigmaYM, 0.5 * parameters.TireRelaxation.SigmaYM, AbsTol = 1e-12);
            testCase.verifyEqual(parameters.TireRelaxation.SigmaXM, [0.1; 0.2], AbsTol = 1e-12);
        end
        function frozenProfileTakesPriorityOverCurrentSelection(testCase)
            profile = getSelectedTireProfile();
            profile.Longitudinal.Mu0 = 0.5 * profile.Longitudinal.Mu0;
            parameters = struct("TireSelectedProfile", profile);
            effective = getEffectiveTireProfile(parameters);
            testCase.verifyEqual(effective, profile);
        end
        function replayingEffectiveParametersDoesNotApplyScaleTwice(testCase)
            parameters = struct("TireMFParameters", ones(29, 1), ...
                "TireRelaxation", struct("SigmaXM", [0.1; 0.2], "SigmaYM", [0.3; 0.4]));
            cfg = struct("Vehicle", struct("TireModel", "mf62_relaxation", ...
                "RelaxationLengthScale", [2, 0.5]));
            first = resolveTireRuntimeParameters(parameters, cfg, DictionaryPath = "missing.sldd");
            repeated = resolveTireRuntimeParameters(first, cfg, DictionaryPath = "missing.sldd");
            testCase.verifyEqual(repeated, first);
        end
        function identicalPhysicalInputsQualifyAsPair(testCase)
            baseline = deriveTirePredictionDiagnostics(testCase.makeResult("mf62"));
            transient = deriveTirePredictionDiagnostics(testCase.makeResult("mf62_relaxation"));
            report = compareTireControlResults(baseline, transient);
            testCase.verifyTrue(report.Passed);
            testCase.verifyEmpty(report.FailedChecks);
        end
        function changedPhysicalParametersRejectPair(testCase)
            baseline = deriveTirePredictionDiagnostics(testCase.makeResult("mf62"));
            transient = deriveTirePredictionDiagnostics(testCase.makeResult("mf62_relaxation"));
            transient.Meta.Provenance.EffectiveParameters.Mass = 321;
            report = compareTireControlResults(baseline, transient);
            testCase.verifyFalse(report.Passed);
            testCase.verifyTrue(any(report.FailedChecks == "SamePhysicalInputs"));
        end
        function incompleteRunCannotQualifyFullEvent(testCase)
            baseline = deriveTirePredictionDiagnostics(testCase.makeResult("mf62"));
            transient = deriveTirePredictionDiagnostics(testCase.makeResult("mf62_relaxation"));
            transient.Meta.Completed = false;
            report = compareTireControlResults(baseline, transient);
            testCase.verifyFalse(report.Passed);
            testCase.verifyTrue(any(report.FailedChecks == "TransientCompleted"));
        end
    end
    methods (Static, Access = private)
        function result = makeResult(model)
            result = createRaceReplayTestResult();
            result.Config.Vehicle = struct("TireModel", model, "DynamicsModel", "7DOF");
            result.Config.Track = struct("Name", "test");
            result.Config.Simulation = struct("StopTime", 3);
            result.Track.ReferenceSpeed = 5 * ones(3, 1);
            result.Track.LateralError = zeros(3, 1);
            result.Controller.YawRateError = zeros(3, 1);
            result.Meta.Completed = true;
            result.Meta.VehicleEnvelopeWithinBoundary = true;
            result.Meta.Replay.Tire.Model = model;
            result.Meta.Replay.Tire.RoadMuLimit = Inf;
            result.Meta.Replay.Tire.Parameters = serializeTireModelMFParameters(getSelectedTireProfile());
            input = [result.Wheel.SlipRatio(1, :), result.Wheel.SlipAngle(1, :), ...
                result.Wheel.CamberAngle(1, :), result.Wheel.NormalLoad(1, :), ...
                ones(1, 4), Inf(1, 4)].';
            force = evaluateTireMF62Codegen(input, result.Meta.Replay.Tire.Parameters);
            result.Tire.FxWheel = repmat(force(1:4).', 3, 1);
            result.Tire.FyWheel = repmat(force(5:8).', 3, 1);
            track = result.Meta.Replay.Track;
            track.Curvature = zeros(3, 1);
            track.ReferenceSpeed = result.Track.ReferenceSpeed;
            result.Meta.Provenance = struct("Source", struct("SHA256", "same_source"), ...
                "EffectiveParameters", struct("Mass", 320), ...
                "EffectiveScenario", struct("Track", track, "Environment", struct("Mu", 1), ...
                    "InitialState", struct("Speed", 5)));
        end
    end
end
