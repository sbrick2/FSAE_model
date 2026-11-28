classdef TestSuspensionAckermannImport < matlab.unittest.TestCase
    % Solved steering curves, profile import, and prediction consistency.
    properties
        Data
        Analysis
        SteeringTable
    end
    methods (TestClassSetup)
        function setup(test)
            root=fileparts(fileparts(fileparts(mfilename('fullpath'))));
            test.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,'suspension_geometry')));
            test.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,'scripts','simulation')));
            test.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,'scripts','path_tracking')));
            test.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,'scripts','ggv')));
            test.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,'scripts','tire')));
            fixture=test.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            exampleTable=readtable(fullfile(root,'suspension_geometry','example_hardpoints.csv'), ...
                VariableNamingRule='preserve',TextType='string');
            leftTable=exampleTable(ismember(exampleTable.Corner,["FL","RL"]),:);
            leftFile=fullfile(fixture.Folder,'left_half_hardpoints.csv');
            writetable(leftTable,leftFile);
            test.Data=readSuspensionHardpoints(leftFile);
            test.Analysis=calculateSuspensionAckermann(test.Data,(-40:2:40)',MirrorMissingCorners=true);
            test.SteeringTable=createSuspensionAckermannTable(test.Analysis);
        end
    end
    methods (Test)
        function reproducesSolvedLinkageAtEverySample(test)
            curves=test.Analysis.Curves;
            wb=test.Analysis.Wheelbase_mm/1000;
            tf=test.Analysis.TrackFront_mm/1000;
            for k=1:height(curves)
                [angles,rack,clamped]=fsaeWheelSteerAngles( ...
                    deg2rad(curves.EquivalentBicycle_deg(k)),wb,tf,0,test.SteeringTable);
                test.verifyEqual(angles,deg2rad([curves.SteerFL_deg(k);curves.SteerFR_deg(k);0;0]),AbsTol=1e-12);
                test.verifyEqual(rack,curves.RackDisplacement_mm(k)/1000,AbsTol=1e-12);
                test.verifyFalse(clamped);
            end
            actual=fsaeWheelSteerAngles(test.SteeringTable(end,1),wb,tf,1,test.SteeringTable);
            ideal=fsaeWheelSteerAngles(test.SteeringTable(end,1),wb,tf,1);
            test.verifyGreaterThan(max(abs(actual-ideal)),deg2rad(1));
        end
        function interpolationAndEndStopsUseCalculatedAngles(test)
            t=test.SteeringTable; query=mean(t(25:26,1));
            wb=test.Analysis.Wheelbase_mm/1000;
            tf=test.Analysis.TrackFront_mm/1000;
            angles=fsaeWheelSteerAngles(query,wb,tf,NaN,t);
            test.verifyEqual(angles(1:2),mean(t(25:26,2:3),1)',AbsTol=1e-12);
            for row=[1,size(t,1)]
                query=t(row,1)+sign(t(row,1));
                [angles,rack,clamped]=fsaeWheelSteerAngles(query,wb,tf,NaN,t);
                test.verifyEqual(angles(1:2),t(row,2:3)',AbsTol=1e-12);
                test.verifyEqual(rack,t(row,4),AbsTol=1e-12);
                test.verifyTrue(clamped);
            end
        end
        function disabledAndHistoricalProfilesRetainFallback(test)
            wb=test.Analysis.Wheelbase_mm/1000;
            tf=test.Analysis.TrackFront_mm/1000;
            vehicle=struct('SuspensionKinematics',struct('Enabled',true,'Ackermann',test.Analysis));
            test.verifyEqual(suspensionAckermannParameters(vehicle),test.SteeringTable);
            vehicle.SuspensionKinematics.Enabled=false;
            disabled=suspensionAckermannParameters(vehicle);
            for angle=[-0.5,0,0.5]
                test.verifyEqual(fsaeWheelSteerAngles(angle,wb,tf,1,disabled), ...
                    fsaeWheelSteerAngles(angle,wb,tf,1),AbsTol=1e-12);
            end
            vehicle.SuspensionKinematics=struct('Enabled',true);
            test.verifyEqual(suspensionAckermannParameters(vehicle),disabled);
        end
        function validBranchDoesNotBridgeUnreachableSamples(test)
            analysis=test.Analysis;
            analysis.Curves.Valid([2,end-1])=false;
            t=createSuspensionAckermannTable(analysis);
            test.verifyEqual(sort(t([1,end],4)),[-36;36]/1000,AbsTol=1e-12);
            analysis.Curves.Valid(:)=false;
            analysis.Curves.Valid(21)=true;
            test.verifyError(@()createSuspensionAckermannTable(analysis),'SuspensionGeometry:AckermannTravel');
        end
        function nonMonotonicAndStaleTablesAreRejected(test)
            analysis=test.Analysis;
            analysis.Curves.EquivalentBicycle_deg(2)=analysis.Curves.EquivalentBicycle_deg(1);
            test.verifyError(@()createSuspensionAckermannTable(analysis),'SuspensionGeometry:AckermannMonotonic');
            profile=test.profile(); profile.Ackermann.RuntimeTable(1,2)=0;
            test.verifyError(@()validateSuspensionKinematicsProfile(profile),'SuspensionGeometry:AckermannTable');
        end
        function sensorMeanInversionUsesTheSameCalculatedCurve(test)
            p=struct('Wheelbase',test.Analysis.Wheelbase_mm/1000, ...
                'TrackFront',test.Analysis.TrackFront_mm/1000, ...
                'AckermannRate',1,'SteeringTable',test.SteeringTable);
            for query=linspace(p.SteeringTable(1,1),p.SteeringTable(end,1),15)
                wheels=fsaeWheelSteerAngles(query,p.Wheelbase,p.TrackFront,p.AckermannRate,p.SteeringTable);
                test.verifyEqual(mechanicalDriverRackFromMeanSteer(mean(wheels(1:2)),p),query,AbsTol=1e-7);
            end
        end
        function guiBuildRecalculatesAndIncludesSteering(test)
            app=suspensionGeometryGUI(test.Data.Source,Visible='off');
            cleanup=onCleanup(@()delete(app.Figure));
            test.verifyTrue(app.Controls.Mirror.Value);
            test.verifyEqual([app.Controls.AckMinimum.Value app.Controls.AckMaximum.Value],[-40 40]);
            profile=app.BuildProfile();
            test.verifyEqual(profile.Ackermann.RuntimeTable,test.SteeringTable,AbsTol=1e-12);
            app.Controls.AckMaximum.Value=30;
            profile=app.BuildProfile();
            test.verifyEqual(max(profile.Ackermann.Curves.RackDisplacement_mm),30);
            test.verifyEqual(max(profile.Ackermann.RuntimeTable(:,4)),0.03,AbsTol=1e-12);
            test.verifyEqual(app.Figure.Visible,matlab.lang.OnOffSwitchState.off);
        end
        function dictionaryCopyReceivesCurveWithoutChangingOtherParameters(test)
            root=fileparts(fileparts(fileparts(mfilename('fullpath'))));
            fixture=test.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            file=string([tempname(fixture.Folder),'.sldd']);
            copyfile(fullfile(root,'data','VehicleData.sldd'),file);
            dictionary=Simulink.data.dictionary.open(file);
            section=getSection(dictionary,'Design Data'); before=getValue(getEntry(section,'Vehicle'));
            close(dictionary);
            receipt=importSuspensionKinematics(test.profile(),DictionaryPath=file,CreateBackup=false);
            dictionary=Simulink.data.dictionary.open(file);
            section=getSection(dictionary,'Design Data'); after=getValue(getEntry(section,'Vehicle'));
            close(dictionary);
            test.verifyEqual(suspensionAckermannParameters(after),test.SteeringTable);
            test.verifyEqual(receipt.Profile.Ackermann.Curves,test.Analysis.Curves);
            test.verifyEqual(rmfield(after,'SuspensionKinematics'),test.withoutProfile(before));
        end
        function quasiStaticSolverUsesImportedCurveForFeasibleAndInfeasibleCases(test)
            root=fileparts(fileparts(fileparts(mfilename('fullpath'))));
            dictionary=Simulink.data.dictionary.open(fullfile(root,'data','VehicleData.sldd'));
            section=getSection(dictionary,'Design Data');parameters=struct;
            for group=["Vehicle","Tire","Aero","Powertrain","Battery","Brake"]
                parameters.(group)=getValue(getEntry(section,group));
            end
            close(dictionary);
            parameters.Vehicle.SuspensionKinematics=test.profile();
            config=createQuasiStaticConfiguration(parameters,AllocationMode='FAST');
            for angle=[-0.2,0.2]
                expected=[interp1(test.SteeringTable(:,1),test.SteeringTable(:,2:3),angle)';0;0];
                result=solveSteadyState(config,8,[0,0],SteeringAngle=angle);
                test.verifyTrue(result.Feasible);
                test.verifyEqual(result.WheelSteerAngle,expected,AbsTol=1e-12);
                result=solveSteadyState(config,8,[0,1e4],SteeringAngle=angle);
                test.verifyFalse(result.Feasible);
                test.verifyEqual(result.WheelSteerAngle,expected,AbsTol=1e-12);
            end
        end
    end
    methods (Access=private)
        function profile=profile(test)
            profile=createSuspensionKinematicsProfile(test.Data,(-30:2:30)',MirrorMissingCorners=true);
            profile.Ackermann=test.Analysis;
            profile.Ackermann.RuntimeTable=test.SteeringTable;
        end
    end
    methods (Static,Access=private)
        function vehicle=withoutProfile(vehicle)
            if isfield(vehicle,'SuspensionKinematics'),vehicle=rmfield(vehicle,'SuspensionKinematics');end
        end
    end
end
