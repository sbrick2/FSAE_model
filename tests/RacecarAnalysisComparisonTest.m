classdef RacecarAnalysisComparisonTest < matlab.unittest.TestCase
    properties (TestParameter)
        ResultType = struct("time", "time_domain", "quasi", "quasi_static")
    end
    methods (TestClassSetup)
        function addPaths(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture( ...
                fullfile(root, "scripts", "reporting")));
        end
    end
    methods (Test)
        function interpolatesOnlyCommonRange(testCase, ResultType)
            [a, b, xPath, yPath] = testCase.pair(ResultType);
            c = compareRacecarAnalysisResults(a, b, ResultType, xPath, yPath);
            testCase.verifyEqual(c.CommonX, [1; 2; 3; 4], AbsTol = 1e-12);
            testCase.verifyEqual(c.Difference, 10 * ones(4, 1), AbsTol = 1e-12);
            testCase.verifyEqual(c.Range, [1, 4], AbsTol = 1e-12);
            testCase.verifyEqual(c.Summary.BMinusA(1:2), testCase.timingChanges(ResultType), AbsTol = 1e-12);
        end

        function timeAxisUsesSeconds(testCase, ResultType)
            [a, b, ~, yPath] = testCase.pair(ResultType);
            xPath = "Time";
            xPath = testCase.timePath(ResultType, xPath);
            c = compareRacecarAnalysisResults(a, b, ResultType, xPath, yPath);
            testCase.verifyEqual(c.Range, [0.1, 0.4], AbsTol = 1e-12);
            testCase.verifyEqual(c.XInfo.Unit, "s");
            testCase.verifyEqual(c.Difference, 10 * ones(4, 1), AbsTol = 1e-12);
        end

        function duplicateDistanceKeepsLastSample(testCase)
            a = testCase.result("time_domain", [0; 0; 2; 4], [99; 10; 12; 14]);
            b = testCase.result("time_domain", [0; 2; 4], [20; 22; 24]);
            c = compareRacecarAnalysisResults(a, b, "time_domain", "Distance", "Vehicle.Speed");
            testCase.verifyEqual(c.Difference, [10; 10; 10], AbsTol = 1e-12);
            testCase.verifyEqual(c.InterpolationRowsA, [2; 3; 4]);
        end

        function doesNotInterpolateAcrossMissingValues(testCase)
            a = testCase.result("time_domain", (0:4)', [10; 11; NaN; 13; 14]);
            b = testCase.result("time_domain", (0:0.5:4)', (20:0.5:24)');
            c = compareRacecarAnalysisResults(a, b, "time_domain", "Distance", "Vehicle.Speed");
            testCase.verifyTrue(all(isnan(c.Difference(4:6))));
            testCase.verifyEqual(c.Difference([1:3, 7:9]), 10 * ones(6, 1), AbsTol = 1e-12);
        end

        function rejectsDisjointRanges(testCase)
            a = testCase.result("time_domain", [0; 1; 2], [10; 11; 12]);
            b = testCase.result("time_domain", [3; 4; 5], [20; 21; 22]);
            testCase.verifyError(@() compareRacecarAnalysisResults(a, b, ...
                "time_domain", "Distance", "Vehicle.Speed"), "FSAE:Analysis:ComparisonOverlap");
        end

        function rejectsWrappedAxis(testCase)
            a = testCase.result("time_domain", [0; 2; 1], [10; 12; 11]);
            b = testCase.result("time_domain", [0; 2; 4], [20; 22; 24]);
            testCase.verifyError(@() compareRacecarAnalysisResults(a, b, ...
                "time_domain", "Distance", "Vehicle.Speed"), "FSAE:Analysis:ComparisonAxis");
        end

        function retainsWheelOrder(testCase)
            [a, b] = testCase.pair("time_domain");
            a.Wheel.NormalLoad = repmat([100, 200, 300, 400], 3, 1);
            b.Wheel.NormalLoad = repmat([110, 220, 330, 440], 5, 1);
            c = compareRacecarAnalysisResults(a, b, "time_domain", "Distance", "Wheel.NormalLoad");
            testCase.verifyEqual(c.Info.ChannelNames, ["FL"; "FR"; "RL"; "RR"]);
            testCase.verifyEqual(c.Difference, repmat([10, 20, 30, 40], 4, 1), AbsTol = 1e-12);
        end

        function catalogIncludesOnlyCommonFields(testCase)
            [a, b] = testCase.pair("time_domain");
            a.Wheel.NormalLoad = ones(3, 4);
            a.Track.PathS = [0; 2; 4]; b.Track.PathS = [1; 2; 3; 4; 5];
            [axesCatalog, parameters] = listRacecarComparisonCatalog(a, b, "time_domain");
            testCase.verifyTrue(ismember("Vehicle.Speed", parameters.Path));
            testCase.verifyFalse(ismember("Wheel.NormalLoad", parameters.Path));
            testCase.verifyFalse(ismember("Track.PathS", axesCatalog.Path));
        end

        function missingTimingRemainsUnavailable(testCase)
            [a, b] = testCase.pair("time_domain");
            b.Metrics = struct;
            c = compareRacecarAnalysisResults(a, b, "time_domain", "Distance", "Vehicle.Speed");
            testCase.verifyTrue(all(isnan(c.Summary.B(1:2))));
            testCase.verifyTrue(all(isnan(c.Summary.BMinusA(1:2))));
        end

        function invalidTimingRemainsUnavailable(testCase)
            [a, b] = testCase.pair("time_domain");
            b.Metrics.EventTiming = struct("IsValid", false);
            c = compareRacecarAnalysisResults(a, b, "time_domain", "Distance", "Vehicle.Speed");
            testCase.verifyTrue(isnan(c.Summary.B(1)));
            testCase.verifyTrue(isnan(c.Summary.BMinusA(1)));
            testCase.verifyEqual(c.Summary.B(2), 4, AbsTol = 1e-12);
        end

        function rejectsMismatchedChannels(testCase)
            [a, b] = testCase.pair("time_domain");
            a.Wheel.NormalLoad = ones(3, 4);
            b.Wheel.NormalLoad = ones(5, 1);
            testCase.verifyError(@() compareRacecarAnalysisResults(a, b, ...
                "time_domain", "Distance", "Wheel.NormalLoad"), "FSAE:Analysis:ComparisonChannels");
        end

        function rejectsMissingPairSamples(testCase)
            [a, b] = testCase.pair("time_domain");
            b.Vehicle.Speed(:) = NaN;
            testCase.verifyError(@() compareRacecarAnalysisResults(a, b, ...
                "time_domain", "Distance", "Vehicle.Speed"), "FSAE:Analysis:ComparisonSamples");
        end

        function rendersOverlayDifferenceAndSummary(testCase, ResultType)
            [a, b, xPath, yPath] = testCase.pair(ResultType);
            group = testCase.createGroup();
            [axesHandles, info] = renderRacecarAnalysisTabs(group, a, ResultType, ...
                "line", xPath, yPath, ComparisonResult = b, ResultLabels = ["first", "second"]);
            testCase.verifyNumElements(group.Children, 3);
            testCase.verifyNumElements(axesHandles, 2);
            lineA = findobj(axesHandles(1), "Type", "line", "LineStyle", "-");
            lineB = findobj(axesHandles(1), "Type", "line", "LineStyle", "--");
            testCase.verifyEqual(lineA.XData(:), [0; 2; 4], AbsTol = 1e-12);
            testCase.verifyEqual(lineB.XData(:), [1; 2; 3; 4; 5], AbsTol = 1e-12);
            testCase.verifyEqual(info.SummaryTable.Data.BMinusA(1), ...
                testCase.timingChanges(ResultType, 1), AbsTol = 1e-12);
        end

        function trackMapsShareColorLimits(testCase, ResultType)
            [a, b, xPath, yPath] = testCase.pair(ResultType);
            group = testCase.createGroup();
            [axesHandles, info] = renderRacecarAnalysisTabs(group, a, ResultType, ...
                "track", xPath, yPath, ComparisonResult = b);
            testCase.verifyNumElements(axesHandles, 3);
            testCase.verifyEqual(axesHandles(1).CLim, axesHandles(2).CLim, AbsTol = 1e-12);
            testCase.verifyEqual(axesHandles(1).CLim, [10, 25], AbsTol = 1e-12);
            delta = findobj(axesHandles(3), "Type", "scatter");
            testCase.verifyEqual(delta.CData(:), 10 * ones(4, 1), AbsTol = 1e-12);
            testCase.verifyTrue(info.IsComparison);
        end

        function wheelComparisonCreatesAllChannelMaps(testCase)
            [a, b] = testCase.pair("time_domain");
            a.Wheel.NormalLoad = repmat([100, 200, 300, 400], 3, 1);
            b.Wheel.NormalLoad = repmat([110, 220, 330, 440], 5, 1);
            group = testCase.createGroup();
            [axesHandles, info] = renderRacecarAnalysisTabs(group, a, "time_domain", ...
                "track", "Distance", "Wheel.NormalLoad", ComparisonResult = b);
            testCase.verifyNumElements(axesHandles, 12);
            testCase.verifyNumElements(group.Children, 9);
            testCase.verifyEqual(info.ChannelNames, ["FL"; "FR"; "RL"; "RR"]);
            testCase.verifyEqual(axesHandles(10).CLim, axesHandles(11).CLim, AbsTol = 1e-12);
            delta = findobj(axesHandles(12), "Type", "scatter");
            testCase.verifyEqual(delta.CData(:), 40 * ones(4, 1), AbsTol = 1e-12);
        end
    end
    methods (Access = private)
        function group = createGroup(testCase)
            fig = uifigure("Visible", "off");
            testCase.addTeardown(@() delete(fig));
            layout = uigridlayout(fig, [1, 1]);
            group = uitabgroup(layout);
        end
    end
    methods (Static, Access = private)
        function [a, b, xPath, yPath] = pair(type)
            a = RacecarAnalysisComparisonTest.result(type, [0; 2; 4], [10; 12; 14]);
            b = RacecarAnalysisComparisonTest.result(type, [1; 2; 3; 4; 5], [21; 22; 23; 24; 25]);
            if type == "time_domain"
                xPath = "Distance"; yPath = "Vehicle.Speed";
            else
                xPath = "SpeedProfile.ProgressS"; yPath = "SpeedProfile.Speed";
            end
        end
        function path = timePath(type, path)
            if type == "quasi_static", path = "SpeedProfile.Time"; end
        end
        function changes = timingChanges(type, index)
            if type == "time_domain", changes = [-2; -1]; else, changes = [-1; -2]; end
            if nargin == 2, changes = changes(index); end
        end
        function r = result(type, x, speed)
            if type == "time_domain"
                r = struct("Time", (0:numel(x)-1)', "Distance", x, ...
                    "Vehicle", struct("Speed", speed, "X", x, "Y", zeros(size(x))), ...
                    "Track", struct, "Metrics", struct("EventTime", 5, "LapTime", 10));
                r.Time = x / 10;
                r.Metrics.EventTime = 5 - (x(1) > 0);
                r.Metrics.LapTime = 10 - 2 * (x(1) > 0);
            else
                r = struct("Track", struct("X", x, "Y", zeros(size(x)), ...
                    "Curvature", zeros(size(x))), ...
                    "SpeedProfile", struct("Speed", speed, "Time", x / 10, ...
                    "ProgressS", x, "LapTime", 10 - 2 * (x(1) > 0)), ...
                    "EventMetric", struct("Time", 5 - (x(1) > 0)));
            end
        end
    end
end
