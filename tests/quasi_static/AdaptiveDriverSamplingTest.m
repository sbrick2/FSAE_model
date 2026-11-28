classdef AdaptiveDriverSamplingTest < matlab.unittest.TestCase
    %ADAPTIVEDRIVERSAMPLINGTEST Verify preview coverage across track spacings.

    properties (TestParameter)
        sampleDistance = struct("default", 0.5, "fine", 0.1, ...
            "finer", 0.05, "nearLimit", 0.02)
    end

    methods (TestClassSetup)
        function addSimulationPath(testCase)
            projectRoot = fileparts(fileparts(fileparts(mfilename("fullpath"))));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture( ...
                fullfile(projectRoot, "scripts", "simulation")));
        end
    end

    methods (Test)
        function testPreviewIntervalsHaveContinuousCoverage( ...
                testCase, sampleDistance)
            previewStep = 0.75;
            halfWindow = resolveAdaptiveCurvatureHalfWindow( ...
                previewStep, 2, sampleDistance);

            testCase.verifyGreaterThanOrEqual( ...
                (2 * halfWindow + 1) * sampleDistance, previewStep);
            testCase.verifyGreaterThanOrEqual(halfWindow, 2);
            testCase.verifyLessThanOrEqual(halfWindow, 20);
            testCase.verifyEqual(halfWindow, round(halfWindow), AbsTol = 1e-12);
        end

        function testPreservesRequestedWiderWindow(testCase)
            halfWindow = resolveAdaptiveCurvatureHalfWindow(0.75, 8, 0.1);

            testCase.verifyEqual(halfWindow, 8, AbsTol = 1e-12);
        end

        function testAllowsMaximumWindowCoverage(testCase)
            halfWindow = resolveAdaptiveCurvatureHalfWindow(0.41, 2, 0.01);

            testCase.verifyEqual(halfWindow, 20, AbsTol = 1e-12);
        end

        function testUnsupportedSpacingReportsCoverageError(testCase)
            testCase.verifyError( ...
                @() resolveAdaptiveCurvatureHalfWindow(0.75, 2, 0.01), ...
                "FSAE:AAD:CurvaturePreviewGap");
        end
    end
end
