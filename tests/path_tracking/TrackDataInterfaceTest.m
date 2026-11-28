classdef TrackDataInterfaceTest < matlab.unittest.TestCase
    %TRACKDATAINTERFACETEST Compact track signals retain all valid samples.

    methods (TestClassSetup)
        function addPaths(testCase)
            root = fileparts(fileparts(fileparts(mfilename("fullpath"))));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture( ...
                fullfile(root,"scripts","track")));
        end
    end

    methods (Test)
        function testCompactCapacityPreservesEveryField(testCase)
            track = TrackDataInterfaceTest.makeTrack(10000);
            track.RacingLineX = track.X + 0.2;
            track.RacingLineY = track.Y - 0.1;
            track.RacingLineHeading = track.Heading;
            track.RacingLineCurvature = track.Curvature;
            track.RacingLineSampleDistance = 0.12;
            track.RacingLineEnvelopeClearance = 0.3 + zeros(10000,1);
            track.RacingLineBoundaryCorrectionSign = -ones(10000,1);
            [data,bus] = makePathTrackingTrackDataInterface(track);
            legacy = makePathTrackingTrackData(track);
            testCase.verifySize(data.X,[16384 1]);
            fields = fieldnames(data);
            testCase.verifyEqual(string({bus.Elements.Name})',string(fields));
            for k=1:numel(fields)
                name = fields{k};
                if isscalar(data.(name))
                    testCase.verifyEqual(data.(name),legacy.(name));
                else
                    testCase.verifyEqual(data.(name),legacy.(name)(1:16384));
                    testCase.verifyEqual(bus.Elements(k).Dimensions,[16384 1]);
                end
            end
            testCase.verifyTrue(data.ReferencePathValid);
        end

        function testCapacityGrowsAcrossBoundary(testCase)
            [data,bus] = makePathTrackingTrackDataInterface( ...
                TrackDataInterfaceTest.makeTrack(16385));
            testCase.verifySize(data.X,[32768 1]);
            testCase.verifyEqual(data.SampleCount,uint32(16385));
            testCase.verifyEqual(data.X(16385),1638.4,AbsTol=1e-10);
            testCase.verifyEqual(bus.Elements(7).Dimensions,[32768 1]);
        end

        function testMaximumLengthRemainsSupported(testCase)
            [data,bus] = makePathTrackingTrackDataInterface( ...
                TrackDataInterfaceTest.makeTrack(262144));
            testCase.verifySize(data.X,[262144 1]);
            testCase.verifyEqual(data.SampleCount,uint32(262144));
            testCase.verifyEqual(data.ReferenceSpeed(end),15);
            testCase.verifyEqual(bus.Elements(end).Dimensions,[262144 1]);
        end

        function testOversizedTrackIsRejected(testCase)
            testCase.verifyError(@() makePathTrackingTrackDataInterface( ...
                TrackDataInterfaceTest.makeTrack(262145)), ...
                "FSAE:PathTrackingTrackTooLong");
        end

        function testStandaloneDefaultRemainsCompatible(testCase)
            data = makePathTrackingTrackData(TrackDataInterfaceTest.makeTrack(20));
            bus = makePathTrackingTrackDataBus();
            testCase.verifySize(data.X,[262144 1]);
            testCase.verifyEqual(bus.Elements(7).Dimensions,[262144 1]);
        end
    end

    methods (Static,Access=private)
        function track = makeTrack(count)
            x = (0:count-1)'*0.1;
            track = struct("X",x,"Y",zeros(count,1), ...
                "Heading",zeros(count,1),"Curvature",zeros(count,1), ...
                "ReferenceSpeed",15+zeros(count,1), ...
                "LeftHalfWidth",1.5+zeros(count,1), ...
                "RightHalfWidth",1.5+zeros(count,1), ...
                "SampleDistance",0.1,"Length",x(end),"IsClosed",false);
        end
    end
end
