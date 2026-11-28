classdef SimulationProvenanceTest < matlab.unittest.TestCase
    properties (Access = private)
        Root
    end
    methods (TestClassSetup)
        function addPaths(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, "scripts", "simulation")));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, "scripts", "ggv")));
        end
    end
    methods (TestMethodSetup)
        function createSourceTree(testCase)
            fixture = testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            testCase.Root = string(fixture.Folder);
            mkdir(fullfile(testCase.Root, "scripts", "ggv"));
            writelines("function y = example; y = 1; end", ...
                fullfile(testCase.Root, "scripts", "ggv", "example.m"));
        end
    end
    methods (Test)
        function sourceContentInvalidatesGGVCache(testCase)
            before = createGGVCacheSignature(struct("Mass", 320), struct("Points", 3), ...
                ProjectRoot = testCase.Root);
            writelines("function y = example; y = 2; end", ...
                fullfile(testCase.Root, "scripts", "ggv", "example.m"));

            after = createGGVCacheSignature(struct("Mass", 320), struct("Points", 3), ...
                ProjectRoot = testCase.Root);

            testCase.verifyNotEqual(after, before);
        end
        function unchangedInputsReuseSameIdentity(testCase)
            before = createGGVCacheSignature(struct("Mass", 320), struct("Points", 3), ...
                ProjectRoot = testCase.Root);
            after = createGGVCacheSignature(struct("Mass", 320), struct("Points", 3), ...
                ProjectRoot = testCase.Root);
            testCase.verifyEqual(after, before);
        end
        function addedDependencyInvalidatesGGVCache(testCase)
            before = createGGVCacheSignature(struct(), struct(), ProjectRoot = testCase.Root);
            writelines("function y = dependency; y = 3; end", ...
                fullfile(testCase.Root, "scripts", "ggv", "dependency.m"));
            after = createGGVCacheSignature(struct(), struct(), ProjectRoot = testCase.Root);
            testCase.verifyNotEqual(after, before);
        end
        function parameterChangesInvalidateGGVCache(testCase)
            before = createGGVCacheSignature(struct("Mass", 320), struct(), ProjectRoot = testCase.Root);
            after = createGGVCacheSignature(struct("Mass", 321), struct(), ProjectRoot = testCase.Root);
            testCase.verifyNotEqual(after, before);
        end
        function nonfiniteParameterValuesHaveDistinctIdentities(testCase)
            before = createGGVCacheSignature(struct("Limit", Inf), struct(), ProjectRoot = testCase.Root);
            after = createGGVCacheSignature(struct("Limit", NaN), struct(), ProjectRoot = testCase.Root);
            testCase.verifyNotEqual(after, before);
        end
        function absoluteAndRelativePathsIdentifySameFile(testCase)
            relative = fingerprintSimulationFiles(testCase.Root, "scripts/ggv/example.m");
            absolute = fingerprintSimulationFiles(testCase.Root, ...
                string(fullfile(testCase.Root, "scripts", "ggv", "example.m")));
            testCase.verifyEqual(absolute, relative);
        end
        function missingFileIsRepresented(testCase)
            fingerprint = fingerprintSimulationFiles(testCase.Root, "data/missing.mat");
            testCase.verifyFalse(fingerprint.Files.Exists);
            testCase.verifyEqual(fingerprint.Files.Path, "data/missing.mat");
        end
        function capturesEffectiveInputsAndWorkingTreeStatus(testCase)
            parameters = struct("Mass", 320, "Limit", Inf);
            scenario = struct("InitialSpeed", 0);
            cfg = struct("Name", "test");

            provenance = createSimulationProvenance(scenario, parameters, cfg);

            testCase.verifyEqual(provenance.EffectiveParameters, parameters);
            testCase.verifyEqual(provenance.EffectiveScenario, scenario);
            testCase.verifyEqual(provenance.EffectiveConfig, cfg);
            testCase.verifyTrue(provenance.Git.StatusAvailable);
            testCase.verifyNotEmpty(provenance.Git.Commit);
            testCase.verifyEqual(strlength(provenance.ParameterSHA256), 64);
            testCase.verifyTrue(all([provenance.Source.Files.Exists]));
        end
        function importedGGVDoesNotClaimCurrentDictionaryAsInput(testCase)
            sourceFile = fullfile(testCase.Root, "savedGGV.mat");
            writelines("stand-in source artifact", sourceFile);

            provenance = createSimulationProvenance(struct(), struct("Mass", 320), ...
                struct(), InputFiles = sourceFile);

            testCase.verifyNumElements(provenance.InputFiles.Files, 1);
            testCase.verifyTrue(provenance.InputFiles.Files.Exists);
            testCase.verifyTrue(endsWith(provenance.InputFiles.Files.Path, "savedGGV.mat"));
        end
    end
end
