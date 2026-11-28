classdef TestSuspensionAckermann < matlab.unittest.TestCase
    properties
        Folder
        Data
    end
    methods (TestMethodSetup)
        function setup(test)
            test.Folder = fileparts(fileparts(mfilename('fullpath')));
            test.applyFixture(matlab.unittest.fixtures.PathFixture(test.Folder));
            fixture = test.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            exampleTable = readtable(fullfile(test.Folder,'example_hardpoints.csv'), ...
                VariableNamingRule='preserve',TextType='string');
            leftTable = exampleTable(ismember(exampleTable.Corner,["FL","RL"]) & ...
                exampleTable.Point ~= "WheelAxisPoint",:);
            filename = fullfile(fixture.Folder,'left_half_hardpoints.csv');
            writetable(leftTable,filename);
            test.Data = readSuspensionHardpoints(filename);
        end
    end
    methods (Test)
        function idealParallelAndReverseDefinitions(test)
            wheelbase = 1500; track = 1100; radius = (2000:500:5000)';
            inner = atan2d(wheelbase,radius-track/2);
            outer = atan2d(wheelbase,radius+track/2);
            ideal = suspensionAckermannMetrics([inner;-outer],[outer;-inner],wheelbase,track);
            test.verifyEqual(ideal.Curves.AckermannPercent,repmat(100,2*numel(radius),1),'AbsTol',1e-10);
            test.verifyEqual(ideal.ModelFit.Rate,1,'AbsTol',1e-10);
            test.verifyLessThan(ideal.ModelFit.RMS_deg,1e-10);
            parallel = suspensionAckermannMetrics([10;-10],[10;-10],wheelbase,track);
            test.verifyEqual(parallel.Curves.AckermannPercent,[0;0],'AbsTol',1e-10);
            test.verifyEqual(parallel.ModelFit.Rate,0,'AbsTol',1e-10);
            reverse = suspensionAckermannMetrics(outer,inner,wheelbase,track);
            test.verifyEqual(reverse.Curves.AckermannPercent,repmat(-100,numel(radius),1),'AbsTol',1e-10);
            test.verifyLessThan(reverse.ModelFit.RateUnclamped,0);
            test.verifyEqual(reverse.ModelFit.Rate,0);
            straight = suspensionAckermannMetrics([0;0.2],[0;0.2],wheelbase,track);
            test.verifyTrue(all(isnan(straight.Curves.AckermannPercent)));
            test.verifyFalse(any(straight.Curves.RateValid));
        end
        function realLinkLengthsAndLeftRightSymmetry(test)
            result = calculateSuspensionAckermann(test.Data,(-8:0.5:8)',MirrorMissingCorners=true);
            test.verifyTrue(all(result.Curves.Valid));
            test.verifyEqual(result.Curves.SteerFL_deg,-flipud(result.Curves.SteerFR_deg),'AbsTol',1e-7);
            schema = suspensionGeometrySchema();
            for wheel=1:2
                solved = result.CornerResults{wheel}; original = solved.StaticPoints_mm;
                lengths = vecnorm(original(schema.Joints,:)-original(schema.Anchors,:),2,2);
                for k=1:height(result.Curves)
                    moved = solved.Poses_mm(:,:,k);
                    current = vecnorm(moved(schema.Joints,:)-moved(schema.Anchors,:),2,2);
                    test.verifyEqual(current,lengths,'AbsTol',1e-5);
                    test.verifyEqual(moved([1 2 4 5],:),original([1 2 4 5],:),'AbsTol',1e-10);
                    test.verifyEqual(moved(7,:)-original(7,:), ...
                        [0 result.Curves.RackDisplacement_mm(k) 0],'AbsTol',1e-8);
                    test.verifyEqual(moved(9,3),original(9,3),'AbsTol',1e-5);
                end
            end
            test.verifyEqual(result.MirroredCorners,"FR");
            test.verifyLessThan(max(result.Curves.ConstraintError_mm),1e-5);
        end
        function staticToeRemovedAndDimensionsRequired(test)
            result = calculateSuspensionAckermann(test.Data,(-5:1:5)', ...
                MirrorMissingCorners=true,InitialCamber_deg=[-2;-1],InitialToe_deg=[0.5;0.2]);
            zero = result.Curves.RackDisplacement_mm==0;
            test.verifyEqual(result.StaticSteer_deg,[-0.5 0.5],'AbsTol',1e-10);
            test.verifyEqual(result.Curves{zero,{'SteerFL_deg','SteerFR_deg'}},[0 0],'AbsTol',1e-10);
            test.verifyError(@()calculateSuspensionAckermann(test.Data,[-5;0;5]), ...
                'SuspensionGeometry:MissingFrontCorner');
            front = test.Data; front.Corners=front.Corners(1);
            front.Points=front.Points(1); front.AxisProvided=front.AxisProvided(1);
            test.verifyError(@()calculateSuspensionAckermann(front,[-5;0;5],MirrorMissingCorners=true), ...
                'SuspensionGeometry:Wheelbase');
            manual = calculateSuspensionAckermann(front,[-5;0;5], ...
                MirrorMissingCorners=true,Wheelbase_mm=1500);
            test.verifyEqual(manual.Wheelbase_mm,1500);
            test.verifyError(@()calculateSuspensionAckermann(test.Data,[-5;0;5], ...
                MirrorMissingCorners=true,RackDirection=[0 0 0]),'SuspensionGeometry:RackDirection');
        end
        function unreachableRackTravelRemainsMissing(test)
            result = calculateSuspensionAckermann(test.Data,[-500;0;500],MirrorMissingCorners=true);
            test.verifyEqual(result.Curves.Valid,[false;true;false]);
            test.verifyTrue(all(isnan(result.Curves.SteerFL_deg([1 3]))));
            test.verifyFalse(any(result.Curves.RateValid));
        end
        function guiViewsExportAndStaleAnalysis(test)
            app = suspensionGeometryGUI(test.Data.Source,Visible='off');
            cleanup = onCleanup(@()delete(app.Figure));
            test.verifyNumElements(app.GeometryAxes,3);
            test.verifyEqual(vertcat(app.GeometryAxes.View),[90 0;0 0;135 22]);
            app.Controls.Mirror.Value=true;
            app.Controls.AckMinimum.Value=-8; app.Controls.AckMaximum.Value=8;
            app.Controls.AckSamples.Value=33;
            result=app.CalculateAckermann();
            test.verifyNotEmpty(result);
            test.verifyTrue(all(result.Curves.Valid));
            test.verifyNumElements(app.AckermannAxes,4);
            profile=app.BuildProfile();
            test.verifyTrue(isfield(profile,'Ackermann'));
            test.verifyEqual(profile.Ackermann.Curves,result.Curves);
            fixture=test.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            app.ExportAckermannTo(fixture.Folder);
            test.verifyNumElements(dir(fullfile(fixture.Folder,'*.png')),4);
            test.verifyNumElements(dir(fullfile(fixture.Folder,'*.csv')),1);
            test.verifyNumElements(dir(fullfile(fixture.Folder,'*.mat')),1);
            app.Controls.AckMaximum.Value=9;
            test.verifyError(@()app.ExportAckermannTo(fixture.Folder),'SuspensionGeometry:StaleAckermann');
            app.Controls.AckMaximum.ValueChangedFcn(app.Controls.AckMaximum,[]);
            state=app.GetState(); test.verifyEmpty(state.Ackermann);
        end
    end
end
