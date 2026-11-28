classdef SaveLapSimulationResultsTest < matlab.unittest.TestCase
    properties (Access = private)
        Result
        Scenario
        Config
    end

    properties (TestParameter)
        NameCase = struct( ...
            "legacy", struct("Input", "baseline_7DOF-fast", ...
                "Expected", "baseline_7DOF-fast"), ...
            "unicodeAndPunctuation", struct( ...
                "Input", "弯道 β 方案🏁 (7DOF) [A+B] 50% & #1@!={},;'~$", ...
                "Expected", "弯道 β 方案🏁 (7DOF) [A+B] 50% & #1@!={},;'~$"), ...
            "internalPeriods", struct("Input", "方案 v1.2", ...
                "Expected", "方案 v1.2"), ...
            "pathCharacters", struct("Input", "方案<>:""/\|?*", ...
                "Expected", "方案_________"), ...
            "controlCharacters", struct( ...
                "Input", "方案" + string(char([0, 9, 10, 13, 31])) + "A", ...
                "Expected", "方案_____A"), ...
            "trailingPeriodsAndSpaces", struct("Input", "方案. .  ", ...
                "Expected", "方案"), ...
            "empty", struct("Input", "", "Expected", "run"), ...
            "onlyPeriodsAndSpaces", struct("Input", " . . ", ...
                "Expected", "run"), ...
            "pathTraversal", struct("Input", "../方案", ...
                "Expected", ".._方案"), ...
            "reservedWord", struct("Input", "CON", "Expected", "CON"))
    end

    methods (TestClassSetup)
        function addPaths(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture( ...
                fullfile(root, "scripts", "simulation")));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture( ...
                fullfile(root, "tests", "helpers")));
        end
    end

    methods (TestMethodSetup)
        function createInputs(testCase)
            fixture = testCase.applyFixture( ...
                matlab.unittest.fixtures.TemporaryFolderFixture);
            testCase.Result = createRaceReplayTestResult();
            testCase.Scenario = struct("Event", "autocross", ...
                "Track", testCase.Result.Meta.Replay.Track);
            testCase.Config = struct("Output", struct( ...
                "ResultsRoot", fixture.Folder, "RunName", "baseline", ...
                "Overwrite", false, "SaveRawSimulationOutput", false, ...
                "SaveFinalTrackView", false));
        end
    end

    methods (Test)
        function savesProvenanceManifestAndEffectiveSnapshots(testCase)
            parameters = struct("Mass", 320, "Limit", Inf);
            provenance = createSimulationProvenance(testCase.Scenario, parameters, testCase.Config);
            result = testCase.Result;
            result.Meta.Provenance = provenance;

            output = saveLapSimulationResults(result, testCase.Scenario, testCase.Config);
            loaded = load(output.ResultFile, "result");
            manifest = testCase.readJson(output.ProvenanceFile);
            summary = testCase.readJson(output.SummaryFile);

            testCase.verifyEqual(loaded.result.Meta.Provenance.EffectiveParameters, parameters);
            testCase.verifyEqual(string(manifest.ParameterSHA256), provenance.ParameterSHA256);
            testCase.verifyEqual(string(summary.SourceSHA256), provenance.Source.SHA256);
            testCase.verifyEqual(string(summary.ProvenanceFile), output.ProvenanceFile);
            testCase.verifyFalse(isfield(manifest, "EffectiveParameters"));
        end
        function savesAndReadsSpecialCharacterNames(testCase, NameCase)
            cfg = testCase.Config;
            cfg.Output.RunName = NameCase.Input;
            result = testCase.Result;
            result.Config = cfg;

            output = saveLapSimulationResults(result, testCase.Scenario, cfg);
            loaded = load(output.ResultFile, "result");
            configRecord = testCase.readJson(output.ConfigFile);
            summary = testCase.readJson(output.SummaryFile);
            [eventFolder, folderName, extension] = fileparts(output.Folder);
            folderName = folderName + extension;

            testCase.verifyTrue(endsWith(folderName, "_" + NameCase.Expected));
            testCase.verifyEqual(eventFolder, ...
                string(fullfile(cfg.Output.ResultsRoot, "autocross")));
            testCase.verifyEqual(loaded.result.Config.Output.RunName, NameCase.Input);
            testCase.verifyEqual(string(configRecord.Config.Output.RunName), NameCase.Input);
            testCase.verifyEqual(string(summary.SavedResult), output.ResultFile);
        end
    end

    methods (Static, Access = private)
        function value = readJson(path)
            fileIdentifier = fopen(path, "r");
            cleanup = onCleanup(@() fclose(fileIdentifier));
            bytes = fread(fileIdentifier, Inf, "*uint8").';
            value = jsondecode(native2unicode(bytes, "UTF-8"));
        end
    end
end
