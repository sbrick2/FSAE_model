classdef TestSuspensionVehicleIntegration < matlab.unittest.TestCase
    properties
        Root
        Data
        Profile
    end
    methods(TestClassSetup)
        function setup(test)
            test.Root=string(fileparts(fileparts(fileparts(mfilename('fullpath')))));
            test.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(test.Root,'suspension_geometry')));
            test.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(test.Root,'scripts','simulation')));
            test.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(test.Root,'scripts','vehicle_10dof')));
            fixture=test.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            exampleTable=readtable(fullfile(test.Root,'suspension_geometry','example_hardpoints.csv'), ...
                VariableNamingRule='preserve',TextType='string');
            leftTable=exampleTable(ismember(exampleTable.Corner,["FL","RL"]) & ...
                exampleTable.Point~="WheelAxisPoint",:);
            leftFile=fullfile(fixture.Folder,'left_half_hardpoints.csv');
            writetable(leftTable,leftFile);
            test.Data=readSuspensionHardpoints(leftFile);
            test.Profile=createSuspensionKinematicsProfile(test.Data,(-50:2:50)',MirrorMissingCorners=true, ...
                InitialCamber_deg=[-2;-1],InitialToe_deg=[0.5;0.2]);
        end
    end
    methods(Test)
        function explicitSymmetryAndSigns(test)
            test.verifyError(@()createSuspensionKinematicsProfile(test.Data), ...
                'SuspensionGeometry:MissingCorner');
            p=test.Profile;
            test.verifyEqual(p.MirroredCorners,["FR";"RR"]);
            test.verifyEqual(p.RuntimeTable(:,2),p.RuntimeTable(:,3),AbsTol=1e-9);
            test.verifyEqual(p.RuntimeTable(:,6),-p.RuntimeTable(:,7),AbsTol=1e-9);
            zero=p.RuntimeTable(:,1)==0;
            test.verifyEqual(rad2deg(p.RuntimeTable(zero,2:5)),[-2 -2 -1 -1],AbsTol=1e-9);
            test.verifyEqual(rad2deg(p.RuntimeTable(zero,6:9)),[-0.5 0.5 -0.2 0.2],AbsTol=1e-9);
        end
        function lookupClipsAndInclinationUsesCommonCoordinates(test)
            p=test.Profile; travel=[-0.06;0.06;0.007;-0.007];
            [camber,steer,clamped]=fsaeSuspensionKinematics(travel,0,0,p.RuntimeTable);
            test.verifyEqual(clamped,[true;true;false;false]);
            bounded=min(0.05,max(-0.05,travel));
            for wheel=1:4
                side=1-2*(mod(wheel,2)==0);
                test.verifyEqual(camber(wheel),side*interp1(p.RuntimeTable(:,1), ...
                    p.RuntimeTable(:,1+wheel),bounded(wheel)),AbsTol=1e-12);
                test.verifyEqual(steer(wheel),interp1(p.RuntimeTable(:,1), ...
                    p.RuntimeTable(:,5+wheel),bounded(wheel)),AbsTol=1e-12);
            end
            [gamma,~,~]=fsaeSuspensionKinematics(zeros(4,1),0,0,p.RuntimeTable);
            test.verifyEqual(gamma(1),-gamma(2),AbsTol=1e-12);
        end
        function disabledBehaviorAndPerRunOverride(test)
            p=test.Profile; p.Enabled=false;
            values=suspensionKinematicsParameters(struct('SuspensionKinematics',p));
            [camber,steer,flags]=fsaeSuspensionKinematics(ones(4,1),0.1,0.1,values);
            test.verifyEqual(camber,zeros(4,1)); test.verifyEqual(steer,zeros(4,1));
            test.verifyFalse(any(flags));
            parameters=struct('Vehicle',struct('SuspensionKinematics',test.Profile));
            cfg=createLapSimulationConfig(); cfg.Vehicle.UseSuspensionKinematics=false;
            configured=applySuspensionKinematicsConfig(parameters,cfg);
            test.verifyFalse(configured.Vehicle.SuspensionKinematics.Enabled);
            test.verifyTrue(parameters.Vehicle.SuspensionKinematics.Enabled);
        end
        function packageValidationAndRoundTrip(test)
            p=test.Profile;
            p.WheelOrder=["FR";"FL";"RL";"RR"];
            test.verifyError(@()validateSuspensionKinematicsProfile(p),'SuspensionGeometry:WheelOrder');
            p=test.Profile; p.RuntimeTable(3,1)=p.RuntimeTable(2,1);
            test.verifyError(@()validateSuspensionKinematicsProfile(p),'SuspensionGeometry:ProfileBreakpoints');
            fixture=test.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            file=fullfile(fixture.Folder,'profile.mat'); suspensionProfile=test.Profile;
            save(file,'suspensionProfile'); loaded=loadSuspensionKinematicsProfile(string(file));
            test.verifyEqual(loaded.RuntimeTable,test.Profile.RuntimeTable);
            cfg=createLapSimulationConfig(); cfg.Vehicle.SuspensionKinematicsFile=string(file);
            configured=applySuspensionKinematicsConfig(struct('Vehicle',struct),cfg);
            test.verifyEqual(configured.Vehicle.SuspensionKinematics.RuntimeTable,test.Profile.RuntimeTable);
        end
        function importWritesOnlyVehicleOnDictionaryCopy(test)
            fixture=test.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            source=fullfile(test.Root,'data','VehicleData.sldd');
            target=fullfile(fixture.Folder,'VehicleData_copy.sldd'); copyfile(source,target);
            dictionary=Simulink.data.dictionary.open(target);
            section=getSection(dictionary,'Design Data');
            vehicle=getValue(getEntry(section,'Vehicle')); tire=getValue(getEntry(section,'Tire'));
            close(dictionary);
            receipt=importSuspensionKinematics(test.Profile,DictionaryPath=string(target));
            test.verifyTrue(isfile(receipt.BackupPath));
            dictionary=Simulink.data.dictionary.open(target);
            cleanup=onCleanup(@()close(dictionary));
            section=getSection(dictionary,'Design Data'); changed=getValue(getEntry(section,'Vehicle'));
            test.verifyEqual(changed.SuspensionKinematics.RuntimeTable,test.Profile.RuntimeTable);
            changed=rmfield(changed,'SuspensionKinematics');
            if isfield(vehicle,'SuspensionKinematics'), vehicle=rmfield(vehicle,'SuspensionKinematics'); end
            test.verifyEqual(changed,vehicle); test.verifyEqual(getValue(getEntry(section,'Tire')),tire);
        end
        function validRangeTrimsToReachableBranch(test)
            p=createSuspensionKinematicsProfile(test.Data,(-300:10:300)',MirrorMissingCorners=true);
            test.verifyTrue(p.TrimmedInvalidTravel);
            test.verifyTrue(all(diff(p.RuntimeTable(:,1))>0));
            test.verifyGreaterThanOrEqual(p.ValidTravel_m(2),0);
            test.verifyLessThanOrEqual(p.ValidTravel_m(1),0);
            test.verifyTrue(all(isfinite(p.RuntimeTable),'all'));
        end
        function resultDiagnosticsMatchSuspensionEquations(test)
            dictionary=Simulink.data.dictionary.open(fullfile(test.Root,'data','VehicleData.sldd'));
            cleanup=onCleanup(@()close(dictionary));
            p=getValue(getEntry(getSection(dictionary,'Design Data'),'Vehicle10DOFSuspension'));
            mechanics=vehicle10DOFSuspensionParameters(p);
            damper=[p.DamperVelocityBreakpoints p.DamperCompressionForce p.DamperReboundForce];
            state=[0.01;0.02;-0.03;0;0;0]; road=[0.005;0;0.08;-0.08];
            [~,~,~,expected]=vehicle10DOFSuspensionDynamics(state,0,0,0,0,road,zeros(4,1),mechanics,damper);
            result=struct('Time',0,'Meta',struct,'Wheel',struct('CamberAngle',[-1 1 -1 1]), ...
                'Vehicle',struct('VerticalPosition',state(1),'RollAngle',state(2),'PitchAngle',state(3)));
            parameters=struct('Vehicle',struct('SuspensionKinematics',test.Profile),'Vehicle10DOFSuspension',p);
            scenario=struct('Environment',struct('RoadHeight',road));
            cfg=createLapSimulationConfig(); cfg.Vehicle.DynamicsModel="10DOF";
            result=attachSuspensionKinematicsResults(result,scenario,parameters,cfg);
            test.verifyEqual(result.Wheel.SuspensionDeflection,expected',AbsTol=1e-12);
            test.verifyEqual(result.Wheel.SuspensionLookupClamped,expected'<-0.05 | expected'>0.05);
            test.verifyEqual(result.Wheel.CamberOutward,[-1 -1 -1 -1]);
        end
    end
end
