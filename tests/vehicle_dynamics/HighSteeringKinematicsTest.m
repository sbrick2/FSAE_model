classdef HighSteeringKinematicsTest < matlab.unittest.TestCase
    % Acute-turn rolling geometry and false traction-control regression.
    properties (TestParameter)
        speed = struct('standstill',0,'crawl',0.03,'low',1.35,'corner',5,'fast',20)
        rack = struct('right',-0.5,'straight',0,'left',0.5)
    end
    methods (TestClassSetup)
        function paths(testCase)
            root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture( ...
                fullfile(root,'scripts','simulation')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture( ...
                fullfile(root,'scripts','unified_control')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture( ...
                fullfile(root,'scripts','tire')));
        end
    end
    methods (Test)
        function pureRollingDoesNotActivateTC(testCase,speed,rack)
            angles = fsaeWheelSteerAngles(rack,1.54,1.2,NaN);
            yaw = speed*tan(rack)/1.54;
            ground = fsaeWheelLongitudinalSpeed(speed,0.693*yaw,yaw, ...
                angles,0.847,1.54,1.2,1.16);
            [slip,scale,active] = testCase.estimate(speed,ground/0.2,ground);
            testCase.verifyEqual(slip,zeros(4,1),'AbsTol',1e-12);
            testCase.verifyEqual(scale,ones(4,1));
            testCase.verifyFalse(any(active));
        end
        function wheelAxesMatchRollingDirections(testCase,rack)
            angles = fsaeWheelSteerAngles(rack,1.54,1.2,1);
            yaw = 5*tan(rack)/1.54;
            vx = 5-yaw*[0.6;-0.6;0.58;-0.58];
            vy = 0.693*yaw+yaw*[0.847;0.847;-0.693;-0.693];
            lateral = -sin(angles).*vx+cos(angles).*vy;
            testCase.verifyEqual(lateral,zeros(4,1),'AbsTol',1e-12);
        end
        function leftAndRightAreMirrored(testCase)
            left = fsaeWheelSteerAngles(0.5,1.54,1.2,1);
            right = fsaeWheelSteerAngles(-0.5,1.54,1.2,1);
            testCase.verifyGreaterThan(left(1),left(2));
            testCase.verifyEqual(right,-left([2 1 4 3]),'AbsTol',1e-12);
        end
        function explicitParallelCalibrationRemainsAvailable(testCase)
            angles = fsaeWheelSteerAngles(0.5,1.54,1.2,0);
            testCase.verifyEqual(angles,[0.5;0.5;0;0],'AbsTol',1e-12);
        end
        function actualSpinStillCutsOnlyAffectedWheel(testCase)
            angles = fsaeWheelSteerAngles(-0.5,1.54,1.2,1);
            yaw = 1.35*tan(-0.5)/1.54;
            ground = fsaeWheelLongitudinalSpeed(1.35,0.693*yaw,yaw, ...
                angles,0.847,1.54,1.2,1.16);
            wheel = ground/0.2;
            wheel(1) = wheel(1)*1.3;
            [~,scale,active] = testCase.estimate(1.35,wheel,ground);
            testCase.verifyEqual(active,[true;false;false;false]);
            testCase.verifyEqual(scale,[0;1;1;1],'AbsTol',1e-12);
        end
        function stationaryWheelSpinIsDetected(testCase)
            [~,scale,active] = testCase.estimate(0,[1;0;0;0],zeros(4,1));
            testCase.verifyEqual(active,[true;false;false;false]);
            testCase.verifyEqual(scale,[0;1;1;1],'AbsTol',1e-12);
        end
    end
    methods (Static,Access=private)
        function [slip,scale,active] = estimate(speed,wheel,ground)
            [~,slip,~,scale,active] = unifiedControlEstimateWheelConstraints( ...
                speed,wheel,0,0,true(4,1),true,false(4,1), ...
                320,9.80665,1.54,0.3,0.45,0.5,1.2,1.16,0.2,0.1, ...
                1.5,50,0.12,0.08,0.25,ground);
        end
    end
end
