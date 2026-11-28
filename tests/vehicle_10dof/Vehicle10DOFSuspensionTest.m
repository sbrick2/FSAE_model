classdef Vehicle10DOFSuspensionTest < matlab.unittest.TestCase
    %VEHICLE10DOFSUSPENSIONTEST Physical invariants of the compiled equations.

    properties
        Parameters
        Mechanics
        DamperMap
    end

    methods (TestClassSetup)
        function readParameters(testCase)
            root = fileparts(fileparts(fileparts(mfilename("fullpath"))));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture( ...
                fullfile(root,"scripts","vehicle_10dof")));
            dictionary = Simulink.data.dictionary.open( ...
                fullfile(root,"data","VehicleData.sldd"));
            cleanup = onCleanup(@() close(dictionary));
            p = getValue(getEntry(getSection(dictionary,"Design Data"), ...
                "Vehicle10DOFSuspension"));
            testCase.Parameters = p;
            testCase.Mechanics = vehicle10DOFSuspensionParameters(p);
            testCase.DamperMap = [p.DamperVelocityBreakpoints, ...
                p.DamperCompressionForce,p.DamperReboundForce];
        end
    end

    methods (Test)
        function testStaticEquilibrium(testCase)
            [derivative,load,camber] = testCase.evaluate( ...
                zeros(6,1),0,0,0,0,zeros(4,1),zeros(4,1));
            testCase.verifyEqual(derivative,zeros(6,1),AbsTol=1e-12);
            testCase.verifyEqual(load,testCase.Parameters.StaticNormalLoad);
            testCase.verifyEqual(camber,zeros(4,1));
        end

        function testDamperDirectionsAndSaturation(testCase)
            p = testCase.Parameters;
            velocity = [0;0.025;-0.25;1];
            [~,~,~,~,actualVelocity,force] = testCase.evaluate( ...
                zeros(6,1),0,0,0,0,zeros(4,1),velocity.*p.MotionRatio);
            expected = [0;20.4;-436.7;324.5]./p.MotionRatio;
            testCase.verifyEqual(actualVelocity,velocity,AbsTol=1e-12);
            testCase.verifyEqual(force,expected,AbsTol=1e-10);
        end

        function testExternalMomentsAndForceConservation(testCase)
            p = testCase.Parameters;
            [derivative,load] = testCase.evaluate( ...
                zeros(6,1),2,3,200,100,zeros(4,1),zeros(4,1));
            expectedRoll = p.Mass*3*p.CGHeight/p.InertiaRoll;
            expectedPitch = (p.CGToFrontAxle*200 - ...
                (p.Wheelbase-p.CGToFrontAxle)*100 - p.Mass*2*p.CGHeight) ...
                /p.InertiaPitch;
            testCase.verifyEqual(derivative(4:6), ...
                [-300/p.Mass;expectedRoll;expectedPitch],AbsTol=1e-11);
            testCase.verifyEqual(sum(load), ...
                p.Mass*(p.Gravity+derivative(4))+300,AbsTol=1e-10);
        end

        function testWheelLiftRespectsLoadFloor(testCase)
            p = testCase.Parameters;
            [derivative,load] = testCase.evaluate( ...
                zeros(6,1),0,0,200,0,-ones(4,1),zeros(4,1));
            testCase.verifyEqual(load,repmat(p.NormalLoadFloor,4,1));
            testCase.verifyEqual(sum(load), ...
                p.Mass*(p.Gravity+derivative(4))+200,AbsTol=1e-10);
        end

        function testKinematicStateOrder(testCase)
            state = [0.01;0.02;-0.03;0.04;0.05;-0.06];
            p = testCase.Parameters;
            [derivative,~,~,deflection] = testCase.evaluate( ...
                state,0,0,0,0,zeros(4,1),zeros(4,1));
            x = [p.CGToFrontAxle;p.CGToFrontAxle; ...
                p.CGToFrontAxle-p.Wheelbase;p.CGToFrontAxle-p.Wheelbase];
            y = [p.TrackFront;-p.TrackFront;p.TrackRear;-p.TrackRear]/2;
            testCase.verifyEqual(derivative(1:3),state(4:6));
            testCase.verifyEqual(deflection,-state(1)-y*state(2)+x*state(3), ...
                AbsTol=1e-12);
        end
    end

    methods (Access=private)
        function varargout = evaluate(testCase,varargin)
            [varargout{1:nargout}] = vehicle10DOFSuspensionDynamics( ...
                varargin{:},testCase.Mechanics,testCase.DamperMap);
        end
    end
end
