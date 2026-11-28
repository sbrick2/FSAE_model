classdef TestSuspensionGeometry < matlab.unittest.TestCase
    properties
        Folder
        Example
    end
    methods (TestMethodSetup)
        function setup(test)
            test.Folder = fileparts(fileparts(mfilename('fullpath')));
            test.applyFixture(matlab.unittest.fixtures.PathFixture(test.Folder));
            test.Example = readSuspensionHardpoints(fullfile(test.Folder,'example_hardpoints.csv'));
        end
    end
    methods (Test)
        function linkLengthsAndUprightRemainRigid(test)
            original = test.Example.Points{1}{:,{'X','Y','Z'}};
            travel = (-50:2:50)';
            solved = solveSuspensionKinematics(original,travel,230);
            test.verifyTrue(all(solved.Curves.Valid));
            schema = suspensionGeometrySchema();
            fixed = schema.Anchors;
            moving = schema.Moving;
            staticLengths = vecnorm(original(schema.Joints,:)-original(fixed,:),2,2);
            for k = 1:numel(travel)
                pose = solved.Poses_mm(:,:,k);
                test.verifyEqual(pose(fixed,:),original(fixed,:),'AbsTol',1e-10);
                lengths = vecnorm(pose(schema.Joints,:)-pose(fixed,:),2,2);
                test.verifyEqual(lengths,staticLengths,'AbsTol',1e-5);
                test.verifyEqual(pose(9,3)-original(9,3),travel(k),'AbsTol',1e-5);
                for row = moving
                    test.verifyEqual(norm(pose(row,:)-pose(9,:)), ...
                        norm(original(row,:)-original(9,:)),'AbsTol',1e-5);
                end
                rotation = solved.Rotations(:,:,k);
                test.verifyEqual(rotation'*rotation,eye(3),'AbsTol',1e-10);
                test.verifyEqual(det(rotation),1,'AbsTol',1e-10);
            end
            zero = travel==0;
            test.verifyEqual(solved.Poses_mm(:,:,zero),original,'AbsTol',1e-10);
            test.verifyEqual(solved.Curves.Camber_deg(zero),0,'AbsTol',1e-10);
            test.verifyEqual(solved.Curves.ToeIn_deg(zero),0,'AbsTol',1e-10);
        end
        function mirroredSidesAndAxleTranslation(test)
            travel = (-40:4:40)';
            reference = solveSuspensionKinematics(test.Example.Points{1},travel,230);
            for k = 2:4
                solved = solveSuspensionKinematics(test.Example.Points{k},travel,230);
                test.verifyTrue(all(solved.Curves.Valid));
                test.verifyEqual(solved.Curves{:,2:8},reference.Curves{:,2:8},'AbsTol',1e-7);
            end
        end
        function actualWorkbookConversionAndReachableTravel(test)
            fixture = test.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            filename = fullfile(fixture.Folder,'cad_chinese_hardpoints.xlsx');
            pointMap = containers.Map( ...
                {'UpperWishboneFront','UpperWishboneRear','UpperWishboneOuter', ...
                 'LowerWishboneFront','LowerWishboneRear','LowerWishboneOuter', ...
                 'TieRodInner','TieRodOuter','WheelCenter'}, ...
                {'上横臂前内点','上横臂后内点','上球头/UCA外点', ...
                 '下横臂前内点','下横臂后内点','下球头/LCA外点', ...
                 '转向拉杆内点','转向拉杆外点','轮心'});
            axles = ["前悬","FL";"后悬","RL"];
            rowsCell = cell(0,5);
            for k = 1:2
                idx = find(test.Example.Corners==axles(k,2),1);
                pts = test.Example.Points{idx}(1:9,:);
                for r = 1:height(pts)
                    rowsCell(end+1,:) = {char(axles(k,1)), pointMap(char(pts.Point(r))), ...
                        -pts.X(r), -pts.Y(r), pts.Z(r)}; %#ok<AGROW>
                end
            end
            cadTable = cell2table(rowsCell,VariableNames={'悬架','硬点','X / mm','Y / mm','Z / mm'});
            writetable(cadTable,filename);
            data = readSuspensionHardpoints(filename);
            test.verifyEqual(data.Corners,["FL";"RL"]);
            test.verifyEqual(data.Convention,"cad");
            test.verifyFalse(any(data.AxisProvided));
            raw = readtable(filename,VariableNamingRule='preserve',TextType='string');
            names = string(raw.Properties.VariableNames);
            columns = zeros(1,3);
            for dim = 1:3
                coordinates = ["X","Y","Z"];
                columns(dim) = find(startsWith(names,coordinates(dim)),1);
            end
            wheelRows = find(erase(strtrim(raw.("硬点"))," ")=="轮心");
            axleNames = raw.("悬架");
            for k = 1:2
                axle = "前"; if k==2, axle = "后"; end
                row = wheelRows(contains(axleNames(wheelRows),axle));
                expected = raw{row,columns}.*[-1 -1 1];
                test.verifyEqual(data.Points{k}{9,{'X','Y','Z'}},expected,'AbsTol',1e-10);
                solved = solveSuspensionKinematics(data.Points{k},(-30:1.2:30)',203.2);
                test.verifyTrue(all(solved.Curves.Valid));
                test.verifyLessThan(max(solved.Curves.ConstraintError_mm),1e-5);
            end
        end
        function unitAndTableOrderingAreExplicit(test)
            points = test.Example.Points{1}(10:-1:1,:);
            points{:,{'X','Y','Z'}} = points{:,{'X','Y','Z'}}/1000;
            data = readSuspensionHardpoints(points,'m');
            test.verifyEqual(data.Points{1},test.Example.Points{1});
            test.verifyError(@()readSuspensionHardpoints(points(1:end-1,:)), ...
                'SuspensionGeometry:MissingPoint');
            duplicated = [points;points(1,:)];
            test.verifyError(@()readSuspensionHardpoints(duplicated), ...
                'SuspensionGeometry:DuplicatePoint');
            points.X(1) = NaN;
            test.verifyError(@()readSuspensionHardpoints(points),'SuspensionGeometry:Coordinates');
        end
        function fileRoundtripAndMissingAxis(test)
            temporary = tempname;
            mkdir(temporary);
            cleanup = onCleanup(@()rmdir(temporary,'s'));
            hardpoints = test.Example.Points{1};
            csv = fullfile(temporary,'points.csv'); mat = fullfile(temporary,'points.mat');
            writetable(hardpoints,csv); save(mat,'hardpoints');
            fromCSV = readSuspensionHardpoints(csv); fromMAT = readSuspensionHardpoints(mat);
            test.verifyEqual(fromCSV.Points{1},hardpoints);
            test.verifyEqual(fromMAT.Points{1},hardpoints);
            data = readSuspensionHardpoints(hardpoints(1:9,:));
            test.verifyFalse(data.AxisProvided(1));
            test.verifyEqual(data.Points{1},hardpoints);
        end
        function unreachableAndSingularGeometry(test)
            solved = solveSuspensionKinematics(test.Example.Points{1},[-800;0;800],230);
            test.verifyEqual(solved.Curves.Valid,[false;true;false]);
            test.verifyTrue(all(isnan(solved.Curves.Camber_deg([1 3]))));
            points = test.Example.Points{1}{:,{'X','Y','Z'}};
            points(7,:) = points(1,:); points(8,:) = points(3,:);
            test.verifyError(@()solveSuspensionKinematics(points,0), ...
                'SuspensionGeometry:Singular');
        end
        function guiCallbacksAndExport(test)
            app = suspensionGeometryGUI(fullfile(test.Folder,'example_hardpoints.csv'),Visible='off');
            cleanup = onCleanup(@()delete(app.Figure));
            test.verifyFalse(app.Figure.UserData.Dirty);
            test.verifyTrue(all(app.Figure.UserData.Result.Curves.Valid));
            test.verifyEqual([app.Controls.Minimum.Value app.Controls.Maximum.Value],[-30 30]);
            test.verifyEqual(app.Controls.Travel.Limits,[-30 30]);
            test.verifyNumElements(app.GeometryAxes,3);
            test.verifyFalse(isfield(app.Controls,'View'));
            test.verifyEqual(vertcat(app.GeometryAxes.View),[90 0;0 0;135 22]);
            test.verifyFalse(app.Controls.AxisVisible.Value);
            for ax = app.GeometryAxes
                points = findall(ax,'Tag','SuspensionHardpoints');
                test.verifyNumElements(points.XData,9);
                helperAxis = findall(ax,'Tag','SuspensionWheelAxis');
                test.verifyEqual(helperAxis.Visible,matlab.lang.OnOffSwitchState.off);
                labels = findall(ax,'Type','text');
                for labelIndex=1:numel(labels)
                    test.verifyFalse(any(startsWith(string(labels(labelIndex).String),"ET ")));
                end
            end
            before = app.GetState();
            app.Controls.AxisVisible.Value = true;
            app.Controls.AxisVisible.ValueChangedFcn(app.Controls.AxisVisible,[]);
            points = findall(app.GeometryAxes(1),'Tag','SuspensionHardpoints');
            test.verifyNumElements(points.XData,10);
            tip = datatip(points,DataIndex=10);
            app.Controls.AxisVisible.Value = false;
            app.Controls.AxisVisible.ValueChangedFcn(app.Controls.AxisVisible,[]);
            test.verifyFalse(isvalid(tip));
            app.Controls.MountPlaneVisible.Value = false;
            app.Controls.MountPlaneVisible.ValueChangedFcn(app.Controls.MountPlaneVisible,[]);
            for ax = app.GeometryAxes
                plane = findall(ax,'Tag','SuspensionMountPlane');
                tire = findall(ax,'Tag','SuspensionTire');
                test.verifyEqual(plane.Visible,matlab.lang.OnOffSwitchState.off);
                test.verifyEqual(tire.Visible,matlab.lang.OnOffSwitchState.on);
            end
            app.Controls.MountPlaneVisible.Value = true;
            app.Controls.MountPlaneVisible.ValueChangedFcn(app.Controls.MountPlaneVisible,[]);
            after = app.GetState();
            test.verifyEqual(after.Result,before.Result);
            test.verifyEqual(after.Data,before.Data);
            names = {'Camber_deg','ToeIn_deg','Caster_deg','KPI_deg', ...
                'LateralDisplacement_mm','ScrubRadius_mm','MechanicalTrail_mm'};
            for k = 1:7
                line = findobj(app.CurveAxes(k),'Type','line','DisplayName','当前');
                test.verifyEqual(line.YData(:),app.Figure.UserData.Result.Curves.(names{k}));
                local = k;
                if k>4, local = k-4; end
                test.verifyEqual(app.CurveAxes(k).Layout.Row,ceil(local/2));
                test.verifyEqual(app.CurveAxes(k).Layout.Column,1+mod(local-1,2));
            end
            app.Controls.SetBaseline.ButtonPushedFcn(app.Controls.SetBaseline,[]);
            test.verifyNotEmpty(app.Figure.UserData.Baseline);
            app.Controls.Group.Value = '下叉臂';
            app.Controls.Group.ValueChangedFcn(app.Controls.Group,[]);
            test.verifySize(app.HardpointTable.Data,[3 4]);
            previous = app.Figure.UserData.Data.Points{1}.Z(6);
            event = struct('Indices',[3 4],'NewData',previous+2);
            app.HardpointTable.CellEditCallback(app.HardpointTable,event);
            test.verifyTrue(app.Figure.UserData.Dirty);
            test.verifyEqual(app.Figure.UserData.Data.Points{1}.Z(6),previous+2);
            test.verifyError(@()app.ExportTo(tempname),'SuspensionGeometry:StaleResults');
            app.Recompute();
            test.verifyFalse(app.Figure.UserData.Dirty);
            app.Controls.Travel.Value = 20;
            app.Controls.Travel.ValueChangedFcn(app.Controls.Travel,[]);
            test.verifyEqual(vertcat(app.GeometryAxes.View),[90 0;0 0;135 22]);
            temporary = tempname; mkdir(temporary);
            cleanFiles = onCleanup(@()rmdir(temporary,'s'));
            app.ExportTo(temporary);
            test.verifyNumElements(dir(fullfile(temporary,'*.png')),10);
            test.verifyNumElements(dir(fullfile(temporary,'*_front.png')),1);
            test.verifyNumElements(dir(fullfile(temporary,'*_side.png')),1);
            test.verifyNumElements(dir(fullfile(temporary,'*_three_d.png')),1);
            test.verifyNumElements(dir(fullfile(temporary,'*_curves.csv')),1);
            app.Controls.Corner.Value = 'RL';
            app.Controls.Corner.ValueChangedFcn(app.Controls.Corner,[]);
            test.verifyEqual(app.Figure.UserData.Corner,"RL");
            test.verifyFalse(app.Figure.UserData.Dirty);
        end
        function missingWheelAxisUsesUserStaticAngles(test)
            fixture = test.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            exampleTable = readtable(fullfile(test.Folder,'example_hardpoints.csv'), ...
                VariableNamingRule='preserve',TextType='string');
            noAxis = exampleTable(ismember(exampleTable.Corner,["FL","RL"]) & ...
                exampleTable.Point ~= "WheelAxisPoint",:);
            filename = fullfile(fixture.Folder,'no_axis_hardpoints.csv');
            writetable(noAxis,filename);
            app = suspensionGeometryGUI(filename,Visible='off');
            cleanup = onCleanup(@()delete(app.Figure));
            test.verifyEqual(app.Controls.Radius.Value,203.2,'AbsTol',1e-10);
            test.verifyEqual(app.Controls.Camber.Enable,matlab.lang.OnOffSwitchState.on);
            app.Controls.Camber.Value = -2;
            app.Controls.Toe.Value = 0.5;
            app.Controls.Camber.ValueChangedFcn(app.Controls.Camber,[]);
            app.Recompute();
            test.verifyFalse(app.Figure.UserData.Dirty);
            curves = app.Figure.UserData.Result.Curves;
            zero = curves.WheelTravel_mm==0;
            test.verifyEqual(curves.Camber_deg(zero),-2,'AbsTol',1e-10);
            test.verifyEqual(curves.ToeIn_deg(zero),0.5,'AbsTol',1e-10);
            app.Controls.Corner.Value = 'RL';
            app.Controls.Corner.ValueChangedFcn(app.Controls.Corner,[]);
            test.verifyEqual(app.Controls.Camber.Value,0);
            test.verifyEqual(app.Controls.Radius.Value,203.2);
            app.Controls.Corner.Value = 'FL';
            app.Controls.Corner.ValueChangedFcn(app.Controls.Corner,[]);
            test.verifyEqual(app.Controls.Camber.Value,-2);
            test.verifyEqual(app.Controls.Toe.Value,0.5);
        end
    end
end
