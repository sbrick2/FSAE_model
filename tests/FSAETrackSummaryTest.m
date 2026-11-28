classdef FSAETrackSummaryTest < matlab.unittest.TestCase
    %FSAETRACKSUMMARYTEST Verify the summary through public result loading.

    properties (Access = private)
        App
        ResultFolder
    end

    methods (TestMethodSetup)
        function launchApp(testCase)
            projectRoot = string(fileparts(fileparts(mfilename("fullpath"))));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture( ...
                fullfile(projectRoot, "apps")));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture( ...
                fullfile(projectRoot, "tests", "helpers")));
            fixture = testCase.applyFixture( ...
                matlab.unittest.fixtures.TemporaryFolderFixture);
            testCase.ResultFolder = string(fixture.Folder);
            testCase.App = FSAESimulationApp(ProjectRoot = projectRoot, Visible = "off");
            testCase.addTeardown(@() delete(testCase.App));
        end
    end

    methods (Test)
        function testSkidpadSeparatesTotalAndScoredMeanAndRefreshes(testCase)
            result = createRaceReplayTestResult();
            result.Time = [10; 30; 50];
            result.Meta.Event = "skidpad";
            result.Meta.Completed = true;
            result.Meta.UserAborted = false;
            result.Config.Track = struct("Name", "skidpad");
            result.Vehicle.Speed = [10; 20; 15];
            result.Vehicle.Ax = [3; -8; 0];
            result.Vehicle.Ay = [-4; 0; 6];
            result.Metrics = struct("EventTime", 40, "LapTime", 40, ...
                "EventTiming", struct("Time", 5, "RightTimedLap", 4, ...
                "LeftTimedLap", 6, "IsValid", true));
            testCase.loadTimeResult(result);

            data = testCase.App.TrackSummaryTable.Data;
            testCase.verifyEqual(testCase.value(data, "赛道"), "skidpad");
            testCase.verifyEqual(testCase.value(data, "总时长"), "40 s");
            testCase.verifyEqual(testCase.value(data, "单圈平均时长"), "5 s");
            testCase.verifyEqual(testCase.value(data, "右侧第二圈时长"), "4 s");
            testCase.verifyEqual(testCase.value(data, "左侧第二圈时长"), "6 s");
            testCase.verifyEqual(testCase.value(data, "最高速度"), "20 m/s");
            testCase.verifyEqual(testCase.value(data, "纵向加速度峰值"), "8 m/s^2");
            testCase.verifyEqual(testCase.value(data, "横向加速度峰值"), "6 m/s^2");
            testCase.verifyEqual(testCase.value(data, "最大合加速度"), "8 m/s^2");
            testCase.verifyEqual(testCase.value(data, "结果有效"), "是");
            testCase.verifyEqual(testCase.value(data, "完成赛项"), "是");

            result.Meta.Event = "acceleration";
            result.Config.Track.Name = "acceleration";
            result.Metrics.EventTiming.Time = 2.5;
            testCase.loadTimeResult(result);

            data = testCase.App.TrackSummaryTable.Data;
            testCase.verifyEqual(testCase.value(data, "赛道"), "acceleration");
            testCase.verifyEqual(testCase.value(data, "赛事时间"), "2.5 s");
            testCase.verifyFalse(any(string(data(:, 1)) == "单圈平均时长"));
            testCase.verifyFalse(any(string(data(:, 1)) == "右侧第二圈时长"));
        end

        function testQuasiSkidpadUsesProfileTotalAndBothValidityFlags(testCase)
            quasiStaticResult = testCase.quasiResult();
            testCase.loadQuasiResult(quasiStaticResult);

            data = testCase.App.QuasiTrackSummaryTable.Data;
            testCase.verifyEqual(testCase.value(data, "赛道"), "skidpad");
            testCase.verifyEqual(testCase.value(data, "总时长"), "3 s");
            testCase.verifyEqual(testCase.value(data, "单圈平均时长"), "0.75 s");
            testCase.verifyEqual(testCase.value(data, "右侧第二圈时长"), "0.5 s");
            testCase.verifyEqual(testCase.value(data, "左侧第二圈时长"), "1 s");
            testCase.verifyEqual(testCase.value(data, "最高速度"), "14 m/s");
            testCase.verifyEqual(testCase.value(data, "纵向加速度峰值"), "2 m/s^2");
            testCase.verifyEqual(testCase.value(data, "横向加速度峰值"), "4 m/s^2");
            testCase.verifyEqual(testCase.value(data, "最大合加速度"), "4.47214 m/s^2");
            testCase.verifyEqual(testCase.value(data, "结果有效"), "是");

            quasiStaticResult.SpeedProfile.IsValid = false;
            quasiStaticResult.SpeedProfile.FailureReason = "速度剖面无效";
            testCase.loadQuasiResult(quasiStaticResult);
            data = testCase.App.QuasiTrackSummaryTable.Data;
            testCase.verifyEqual(testCase.value(data, "结果有效"), "否");
            testCase.verifyEqual(testCase.value(data, "计时有效"), "是");
            testCase.verifyEqual(testCase.value(data, "无效原因"), "速度剖面无效");
        end

        function testAbortedTimeResultShowsMissingPeaksAndTimingFailure(testCase)
            result = createRaceReplayTestResult();
            result.Meta.Event = "skidpad";
            result.Meta.Valid = false;
            result.Meta.Completed = false;
            result.Meta.UserAborted = true;
            result.Vehicle.Speed = NaN(3, 1);
            result.Vehicle.Ax = [];
            result.Vehicle.Ay = [];
            result.Metrics = struct("EventTime", 3, "LapTime", 40, ...
                "EventTiming", struct("Time", NaN, "IsValid", false, ...
                "FailureReason", "未完成计时区间"));
            testCase.loadTimeResult(result);

            data = testCase.App.TrackSummaryTable.Data;
            testCase.verifyEqual(testCase.value(data, "总时长"), "3 s");
            testCase.verifyEqual(testCase.value(data, "单圈平均时长"), "—");
            testCase.verifyEqual(testCase.value(data, "右侧第二圈时长"), "—");
            testCase.verifyEqual(testCase.value(data, "最高速度"), "—");
            testCase.verifyEqual(testCase.value(data, "纵向加速度峰值"), "—");
            testCase.verifyEqual(testCase.value(data, "最大合加速度"), "—");
            testCase.verifyEqual(testCase.value(data, "结果有效"), "否");
            testCase.verifyEqual(testCase.value(data, "完成赛项"), "否");
            testCase.verifyEqual(testCase.value(data, "用户中止"), "是");
            testCase.verifyEqual(testCase.value(data, "计时有效"), "否");
            testCase.verifyEqual(testCase.value(data, "无效原因"), "未完成计时区间");
        end

        function testQuasiMissingFlagsAndAccelerationRemainUnknown(testCase)
            quasiStaticResult = testCase.quasiResult();
            quasiStaticResult.Event = "autocross";
            quasiStaticResult.Track.Name = "fsg2026";
            quasiStaticResult.SpeedProfile = rmfield(quasiStaticResult.SpeedProfile, ...
                ["IsValid", "Time", "LateralAcceleration"]);
            testCase.loadQuasiResult(quasiStaticResult);

            data = testCase.App.QuasiTrackSummaryTable.Data;
            testCase.verifyEqual(testCase.value(data, "赛道"), "fsg2026");
            testCase.verifyEqual(testCase.value(data, "结果有效"), "—");
            testCase.verifyEqual(testCase.value(data, "计时有效"), "是");
            testCase.verifyEqual(testCase.value(data, "纵向加速度峰值"), "—");
            testCase.verifyEqual(testCase.value(data, "横向加速度峰值"), "—");
            testCase.verifyEqual(testCase.value(data, "最大合加速度"), "—");
            testCase.verifyFalse(any(string(data(:, 1)) == "单圈平均时长"));
        end

        function testLegacyResultUsesSavedMetricsAndElapsedTime(testCase)
            result = createRaceReplayTestResult();
            result.Config.Track = struct("Name", "fsg2026");
            result.Vehicle.Speed = [];
            result.Vehicle.Ax = [];
            result.Vehicle.Ay = [];
            result.Metrics = struct("LapTime", 2.5, "MaximumSpeed", 15, ...
                "MaximumLongitudinalAcceleration", 8, ...
                "MaximumLateralAcceleration", 7, "MaximumAcceleration", 10);
            testCase.loadTimeResult(result);

            data = testCase.App.TrackSummaryTable.Data;
            testCase.verifyEqual(testCase.value(data, "赛道"), "fsg2026");
            testCase.verifyEqual(testCase.value(data, "总时长"), "3 s");
            testCase.verifyEqual(testCase.value(data, "赛事时间"), "2.5 s");
            testCase.verifyEqual(testCase.value(data, "最高速度"), "15 m/s");
            testCase.verifyEqual(testCase.value(data, "纵向加速度峰值"), "8 m/s^2");
            testCase.verifyEqual(testCase.value(data, "横向加速度峰值"), "7 m/s^2");
            testCase.verifyEqual(testCase.value(data, "最大合加速度"), "10 m/s^2");
            testCase.verifyEqual(testCase.value(data, "完成赛项"), "—");
            testCase.verifyEqual(testCase.value(data, "计时有效"), "—");
        end
    end

    methods (Access = private)
        function loadTimeResult(testCase, result)
            file = fullfile(testCase.ResultFolder, "result.mat");
            save(file, "result");
            testCase.App.loadResult(file);
        end

        function loadQuasiResult(testCase, quasiStaticResult)
            file = fullfile(testCase.ResultFolder, "quasi.mat");
            save(file, "quasiStaticResult");
            testCase.App.loadQuasiStaticResult(file);
        end
    end

    methods (Static, Access = private)
        function text = value(data, name)
            text = string(data{string(data(:, 1)) == name, 2});
        end

        function result = quasiResult()
            result = struct("Event", "skidpad", "Track", ...
                struct("Name", "skidpad", "X", [0; 1; 2], "Y", [0; 0; 0]), ...
                "SpeedProfile", struct("LapTime", 3, "TrackLength", 30, ...
                    "Speed", [10; 12; 14], "Time", [0; 1; 2; 3], ...
                    "ProgressS", [0; 10; 20], "LateralAcceleration", [-4; 3; 0], ...
                    "IsValid", true), ...
                "EventMetric", struct("Time", 0.75, "Distance", 7.5, ...
                    "RightTimedLap", 0.5, "LeftTimedLap", 1, "IsValid", true));
        end
    end
end
