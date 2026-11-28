classdef TireModelPreviewTest < matlab.unittest.TestCase
    properties (Access = private)
        Profile
        Relaxation
        DictionaryPath
    end

    methods (TestMethodSetup)
        function prepareData(testCase)
            root = string(fileparts(fileparts(fileparts(mfilename('fullpath')))));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, 'scripts', 'tire')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, 'apps')));
            folder = testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            [~, token] = fileparts(folder.Folder);
            testCase.DictionaryPath = fullfile(folder.Folder, string(token) + '.sldd');
            copyfile(fullfile(root, 'data', 'VehicleData.sldd'), testCase.DictionaryPath);
            dictionary = Simulink.data.dictionary.open(testCase.DictionaryPath);
            cleanup = onCleanup(@() close(dictionary));
            section = getSection(dictionary, 'Design Data');
            testCase.Profile = getValue(getEntry(section, 'TireSelectedProfile'));
            testCase.Relaxation = getValue(getEntry(section, 'TireRelaxation'));
        end
    end

    methods (Test)
        function roadLimitBoundsCombinedForces(testCase)
            preview = createTireModelPreview(testCase.Profile, 'mf62', testCase.Relaxation, ...
                Curve = 'combined', NormalLoadN = 600, RoadMuLimit = 0.5);
            testCase.verifyLessThanOrEqual(max(hypot(preview.Y(:, 1), preview.Y(:, 2))), 300 + 1e-9);
            testCase.verifyGreaterThan(max(abs(preview.Y), [], 'all'), 100);
        end

        function unloadedTireProducesNoForce(testCase)
            preview = createTireModelPreview(testCase.Profile, 'mf62_relaxation', testCase.Relaxation, ...
                Curve = 'combined', NormalLoadN = 0);
            testCase.verifyEqual(preview.Y, zeros(size(preview.Y)));
        end

        function zeroGripProducesNoForce(testCase)
            preview = createTireModelPreview(testCase.Profile, 'mf62', testCase.Relaxation, ...
                Curve = 'combined', RoadGripScale = 0);
            testCase.verifyEqual(preview.Y, zeros(size(preview.Y)));
        end

        function relaxationConvergesAndDependsOnSpeed(testCase)
            slow = createTireModelPreview(testCase.Profile, 'mf62_relaxation', testCase.Relaxation, ...
                Curve = 'relaxation', TransportSpeedMps = 5);
            fast = createTireModelPreview(testCase.Profile, 'mf62_relaxation', testCase.Relaxation, ...
                Curve = 'relaxation', TransportSpeedMps = 10);
            reverse = createTireModelPreview(testCase.Profile, 'mf62_relaxation', testCase.Relaxation, ...
                Curve = 'relaxation', TransportSpeedMps = -10);
            testCase.verifyEqual(fast.Y, reverse.Y, AbsTol = 1e-12);
            testCase.verifyEqual(fast.Y(end, 1:2), fast.Y(end, 3:4), RelTol = 0.01);
            testCase.verifyGreaterThan(norm(fast.Y(1, 1:2) - fast.Y(1, 3:4)), 100);
            testCase.verifyLessThan(norm(fast.Y(5, 1:2) - fast.Y(5, 3:4)), ...
                norm(slow.Y(5, 1:2) - slow.Y(5, 3:4)));
        end

        function lateralMapReportsOutOfDomainAndRejectsMissingData(testCase)
            preview = createTireModelPreview(testCase.Profile, 'ttc_map', testCase.Relaxation, ...
                NormalLoadN = 1e5);
            testCase.verifyEqual(preview.OutOfDomainPercent, 100);
            testCase.verifyTrue(all(isfinite(preview.Y)));
            testCase.verifyError(@() createTireModelPreview(testCase.Profile, ...
                'ttc_map', testCase.Relaxation, Curve = 'longitudinal'), ...
                'FSAE:TirePreview:NoLongitudinalData');
            testCase.verifyError(@() createTireModelPreview(testCase.Profile, ...
                'ttc_map', testCase.Relaxation, Curve = 'relaxation'), ...
                'FSAE:TirePreview:NoMapTransient');
        end

        function panelAppliesSelectionToIsolatedDictionary(testCase)
            fig = uifigure(Visible = 'off');
            testCase.addTeardown(@() delete(fig));
            panel = FSAETireModelPanel(fig, DictionaryPath = testCase.DictionaryPath);
            panel.setModel('mf62_relaxation');
            selection = panel.applySelection();
            dictionary = Simulink.data.dictionary.open(testCase.DictionaryPath);
            cleanup = onCleanup(@() close(dictionary));
            saved = getValue(getEntry(getSection(dictionary, 'Design Data'), 'TireSelection'));
            testCase.verifyEqual(selection.ModelMode, uint8(3));
            testCase.verifyEqual(saved.ModelMode, uint8(3));
            testCase.verifyEqual(saved.ProfileName, testCase.Profile.Name);
            testCase.verifyTrue(isfield(panel.LastPreview, 'Y'));
            testCase.verifyEqual(height(panel.RelaxationTable.Data), 3);
        end

        function blockedApplyPreservesDictionarySelection(testCase)
            fig = uifigure(Visible = 'off');
            testCase.addTeardown(@() delete(fig));
            dictionary = Simulink.data.dictionary.open(testCase.DictionaryPath);
            cleanup = onCleanup(@() close(dictionary));
            entry = getEntry(getSection(dictionary, 'Design Data'), 'TireSelection');
            original = getValue(entry);
            panel = FSAETireModelPanel(fig, DictionaryPath = testCase.DictionaryPath, ...
                BeforeApply = @(model) error('FSAE:Test:Busy', 'Simulation is running.'));
            panel.setModel('mf62_relaxation');
            testCase.verifyError(@() panel.applySelection(), 'FSAE:Test:Busy');
            testCase.verifyEqual(getValue(entry), original);
        end

        function characteristicsEngineComputesFullMF62Suite(testCase)
            result = evaluateTireModelCharacteristics(testCase.Profile, 'mf62', testCase.Relaxation, ...
                NormalLoadN = 600, RoadMuLimit = 0.5, AutoSmooth = true);
            testCase.verifyEqual(result.Capabilities.LayoutMode, "full");
            testCase.verifyEqual(numel(result.ChartSpecs), 11);
            testCase.verifyEqual(result.NormalLoadsN, 600 .* [0.50, 0.75, 1.00, 1.25, 1.50], AbsTol = 1e-12);
            testCase.verifyEqual(height(result.Characteristics), 5);
            testCase.verifyEqual(width(result.Characteristics), 9);
            testCase.verifyTrue(all(isfinite(result.Characteristics.PeakMuX)));
            testCase.verifyTrue(all(isfinite(result.Characteristics.PeakMuY)));
            testCase.verifyTrue(all(result.Characteristics.LongitudinalStiffness_N > 0));
            testCase.verifyTrue(all(result.Characteristics.CorneringStiffness_N_per_rad > 0));
            % 平滑后仍严格遵守 RoadMuLimit 摩擦圆上限
            testCase.verifyLessThanOrEqual(max(abs(result.PureLongitudinal.Fx(:, 3))), 300 + 1e-9);
            testCase.verifyLessThanOrEqual(max(abs(result.PureLateral.Fy(:, 3))), 300 + 1e-9);
            testCase.verifyLessThanOrEqual(max(hypot(result.CombinedKappa.Fx, result.CombinedKappa.Fy), [], 'all'), 300 + 1e-9);
        end

        function characteristicsEngineHandlesZeroLoadAndZeroGrip(testCase)
            zeroLoad = evaluateTireModelCharacteristics(testCase.Profile, 'mf62', testCase.Relaxation, ...
                NormalLoadN = 0);
            testCase.verifyEqual(zeroLoad.PureLongitudinal.Fx, zeros(size(zeroLoad.PureLongitudinal.Fx)));
            testCase.verifyEqual(zeroLoad.PureLateral.Fy, zeros(size(zeroLoad.PureLateral.Fy)));

            zeroGrip = evaluateTireModelCharacteristics(testCase.Profile, 'mf62', testCase.Relaxation, ...
                NormalLoadN = 667, RoadGripScale = 0);
            testCase.verifyEqual(zeroGrip.CombinedGrid.ForceCoefficient, zeros(size(zeroGrip.CombinedGrid.ForceCoefficient)));

            fig = uifigure(Visible = 'off');
            testCase.addTeardown(@() delete(fig));
            ax = uiaxes(fig);
            for k = 1:numel(zeroLoad.ChartSpecs)
                plotTireCharacteristicChart(ax, zeroLoad, string(zeroLoad.ChartSpecs(k).Key));
                plotTireCharacteristicChart(ax, zeroGrip, string(zeroGrip.ChartSpecs(k).Key));
            end
        end

        function characteristicsEngineSupportsRelaxationAndMatchesSteadyLimits(testCase)
            steady = evaluateTireModelCharacteristics(testCase.Profile, 'mf62', testCase.Relaxation, ...
                NormalLoadN = 667, TransportSpeedMps = 10);
            slow = evaluateTireModelCharacteristics(testCase.Profile, 'mf62_relaxation', testCase.Relaxation, ...
                NormalLoadN = 667, TransportSpeedMps = 5);
            fast = evaluateTireModelCharacteristics(testCase.Profile, 'mf62_relaxation', testCase.Relaxation, ...
                NormalLoadN = 667, TransportSpeedMps = 10);
            testCase.verifyEqual(steady.Characteristics{:, :}, fast.Characteristics{:, :}, AbsTol = 1e-12);
            testCase.verifyTrue(fast.Relaxation.Available);
            testCase.verifyEqual([fast.Relaxation.Fx(end), fast.Relaxation.Fy(end)], ...
                [fast.Relaxation.FxSteady(end), fast.Relaxation.FySteady(end)], RelTol = 0.01);
            testCase.verifyLessThan(norm([fast.Relaxation.Fx(5), fast.Relaxation.Fy(5)] - ...
                [fast.Relaxation.FxSteady(5), fast.Relaxation.FySteady(5)]), ...
                norm([slow.Relaxation.Fx(5), slow.Relaxation.Fy(5)] - ...
                [slow.Relaxation.FxSteady(5), slow.Relaxation.FySteady(5)]));
        end

        function characteristicsEngineBuildsLateralMapLayoutAndCoverage(testCase)
            inDomain = evaluateTireModelCharacteristics(testCase.Profile, 'ttc_map', testCase.Relaxation, ...
                NormalLoadN = 667);
            testCase.verifyEqual(inDomain.Capabilities.LayoutMode, "ttc_lateral_map");
            testCase.verifyEqual(numel(inDomain.ChartSpecs), 8);
            testCase.verifyTrue(inDomain.MapCoverage.Available);
            testCase.verifyGreaterThan(numel(inDomain.MapCoverage.AlphaDeg), 100);
            testCase.verifyFalse(inDomain.PureLongitudinal.Available);
            testCase.verifyFalse(inDomain.CombinedGrid.Available);

            outDomain = evaluateTireModelCharacteristics(testCase.Profile, 'ttc_map', testCase.Relaxation, ...
                NormalLoadN = 1e5);
            testCase.verifyEqual(outDomain.OutOfDomainPercent, 100);
            testCase.verifyTrue(all(isfinite(outDomain.PureLateral.Fy), 'all'));
        end

        function panelRendersAllChartTabsAndPopulatesCharacteristicsTable(testCase)
            fig = uifigure(Visible = 'off');
            testCase.addTeardown(@() delete(fig));
            panel = FSAETireModelPanel(fig, DictionaryPath = testCase.DictionaryPath);

            testCase.verifyEqual(numel(panel.ChartTabs), 11);
            testCase.verifyEqual(height(panel.CharacteristicsTable.Data), 5);
            testCase.verifyEqual(width(panel.CharacteristicsTable.Data), 9);

            % 逐个切换所有 MF62 特性标签页并确认坐标轴实时渲染
            for index = 1:numel(panel.LastCharacteristics.ChartSpecs)
                key = string(panel.LastCharacteristics.ChartSpecs(index).Key);
                panel.selectChart(key);
                testCase.verifyEqual(string(panel.CurveDropDown.Value), key);
                testCase.verifyEqual(string(panel.LastPreview.ChartKey), key);
                testCase.verifyNotEmpty(panel.Axes.Children);
            end

            % 测试自定义多载荷列表
            panel.NormalLoadsField.Value = '400, 700, 1000';
            panel.updatePreview();
            testCase.verifyEqual(height(panel.CharacteristicsTable.Data), 3);
            testCase.verifyEqual(panel.LastCharacteristics.NormalLoadsN, [400, 700, 1000], AbsTol = 1e-12);

            % 测试无效多载荷输入报错但不崩溃
            panel.NormalLoadsField.Value = 'invalid_load';
            panel.updatePreview();
            testCase.verifyEmpty(fieldnames(panel.LastPreview));
            testCase.verifySubstring(string(panel.StatusLabel.Text), "多载荷列表");

            % 恢复有效多载荷并切换到 TTC Map 验证 8 个诊断标签页
            panel.NormalLoadsField.Value = '';
            panel.setModel('ttc_map');
            testCase.verifyEqual(numel(panel.ChartTabs), 8);
            for index = 1:numel(panel.LastCharacteristics.ChartSpecs)
                key = string(panel.LastCharacteristics.ChartSpecs(index).Key);
                panel.selectChart(key);
                testCase.verifyNotEmpty(panel.Axes.Children);
            end

            % 验证独立多标签图窗导出
            popFig = panel.openCharacteristicsFigure(Visible = 'off');
            testCase.addTeardown(@() delete(popFig));
            popTabGroup = findobj(popFig, 'Type', 'uitabgroup');
            testCase.verifyEqual(numel(popTabGroup.Children), 8);
        end

        function panelSupportsMultiProfileSelectionAndFullTTCMap(testCase)
            fig = uifigure(Visible = 'off');
            testCase.addTeardown(@() delete(fig));
            panel = FSAETireModelPanel(fig, DictionaryPath = testCase.DictionaryPath);

            profileNames = string(panel.ProfileDropDown.ItemsData);
            testCase.verifyGreaterThanOrEqual(numel(profileNames), 30);
            testCase.verifyEqual(string(panel.ProfileDropDown.Value), "Round9_43075_R20_Rim7");

            % 切换到带实测纵滑与联合滑移的 Round 9 轮胎，验证全维 TTC Map（10 个标签页）
            testCase.verifyTrue(any(profileNames == "Round9_43100_R20_Rim7"));
            panel.ProfileDropDown.Value = 'Round9_43100_R20_Rim7';
            panel.ModelDropDown.Value = 'ttc_map';
            panel.updatePreview();
            testCase.verifyEqual(panel.LastCharacteristics.Capabilities.LayoutMode, "ttc_full_map");
            testCase.verifyEqual(numel(panel.ChartTabs), 10);
            for key = ["pure_longitudinal", "force_plane", "resultant_contour"]
                panel.selectChart(key);
                testCase.verifyNotEmpty(panel.Axes.Children);
            end

            % 验证 Round 8 与 Round 6 新入库档案也可正常计算并填充特性汇总表
            for targetName = ["Round8_43075_R25B_Rim7", "Round6_43105_R25B_Rim7"]
                testCase.verifyTrue(any(profileNames == targetName));
                panel.ProfileDropDown.Value = char(targetName);
                panel.ModelDropDown.Value = 'mf62';
                panel.updatePreview();
                testCase.verifyEqual(height(panel.CharacteristicsTable.Data), 5);
                testCase.verifyTrue(all(isfinite(panel.CharacteristicsTable.Data.PeakMuY)));
            end
        end

        function resolveTireProfileRadiiCoversAllInstalledProfiles(testCase)
            dictionary = Simulink.data.dictionary.open(testCase.DictionaryPath);
            cleanup = onCleanup(@() close(dictionary));
            database = loadTireDatabase();
            for k = 1:numel(database.Profiles)
                p = database.Profiles(k);
                [re, r0] = resolveTireProfileRadii(p);
                testCase.verifyGreaterThan(re, 0.18);
                testCase.verifyLessThan(re, 0.28);
                testCase.verifyGreaterThan(r0, 0.19);
                testCase.verifyLessThan(r0, 0.28);
            end
            names = string({database.Profiles.Name});
            [~, r16] = resolveTireProfileRadii(database.Profiles(names == "Round9_43075_R20_Rim7"));
            [~, r18] = resolveTireProfileRadii(database.Profiles(names == "Round6_41100_LCO_Rim7"));
            [~, r205] = resolveTireProfileRadii(database.Profiles(names == "Round9_43164_R20_Rim7"));
            [~, r470] = resolveTireProfileRadii(database.Profiles(names == "Round8_Continental_43329_Rim7"));
            [~, r510] = resolveTireProfileRadii(database.Profiles(names == "Round6_Continental_4914_Rim7"));
            testCase.verifyEqual(r16, 16 * 0.0254 / 2, AbsTol = 1e-6);
            testCase.verifyEqual(r18, 18 * 0.0254 / 2, AbsTol = 1e-6);
            testCase.verifyEqual(r205, 20.5 * 0.0254 / 2, AbsTol = 1e-6);
            testCase.verifyEqual(r470, 0.235, AbsTol = 1e-6);
            testCase.verifyEqual(r510, 0.255, AbsTol = 1e-6);
        end

        function panelApplySynchronizesVehicleRadiusWhenCheckedAndSkipsWhenUnchecked(testCase)
            fig = uifigure(Visible = 'off');
            testCase.addTeardown(@() delete(fig));
            panel = FSAETireModelPanel(fig, DictionaryPath = testCase.DictionaryPath);
            testCase.verifyTrue(logical(panel.SyncRadiusCheckBox.Value));

            % 切换到 20.5 寸轮胎并应用，确认自由半径、有效半径及控制器别名同步更新
            panel.ProfileDropDown.Value = 'Round9_43164_R20_Rim7';
            panel.updatePreview();
            selection = panel.applySelection();
            testCase.verifyTrue(selection.RadiusSynchronized);
            testCase.verifyGreaterThan(selection.EffectiveRadiusM, 0.25);
            testCase.verifyEqual(selection.UnloadedRadiusM, 20.5 * 0.0254 / 2, AbsTol = 1e-6);

            dictionary = Simulink.data.dictionary.open(testCase.DictionaryPath);
            cleanup = onCleanup(@() close(dictionary));
            section = getSection(dictionary, 'Design Data');
            tire = getValue(getEntry(section, 'Tire'));
            testCase.verifyEqual(tire.EffectiveRadius.Value, selection.EffectiveRadiusM, AbsTol = 1e-12);
            testCase.verifyEqual(tire.UnloadedRadius.Value, selection.UnloadedRadiusM, AbsTol = 1e-12);
            testCase.verifyGreaterThanOrEqual(tire.EffectiveRadius.Value, tire.EffectiveRadius.LowerBound);
            testCase.verifyLessThanOrEqual(tire.EffectiveRadius.Value, tire.EffectiveRadius.UpperBound);
            tvRe = getValue(getEntry(section, 'TorqueVectoringTireEffectiveRadius'));
            ucRe = getValue(getEntry(section, 'UnifiedControlTireEffectiveRadius'));
            testCase.verifyEqual(double(tvRe.Value), selection.EffectiveRadiusM, AbsTol = 1e-12);
            testCase.verifyEqual(double(ucRe.Value), selection.EffectiveRadiusM, AbsTol = 1e-12);
            clear cleanup dictionary

            % 取消勾选后切换回 16 寸轮胎，仅更新档案而不改动 Tire.EffectiveRadius
            expectedKeptRadius = selection.EffectiveRadiusM;
            panel.SyncRadiusCheckBox.Value = false;
            panel.ProfileDropDown.Value = 'Round9_43075_R20_Rim7';
            panel.updatePreview();
            selection2 = panel.applySelection();
            testCase.verifyFalse(selection2.RadiusSynchronized);

            dictionary2 = Simulink.data.dictionary.open(testCase.DictionaryPath);
            cleanup2 = onCleanup(@() close(dictionary2));
            section2 = getSection(dictionary2, 'Design Data');
            tire2 = getValue(getEntry(section2, 'Tire'));
            savedSel2 = getValue(getEntry(section2, 'TireSelection'));
            testCase.verifyEqual(savedSel2.ProfileName, "Round9_43075_R20_Rim7");
            testCase.verifyEqual(tire2.EffectiveRadius.Value, expectedKeptRadius, AbsTol = 1e-12);
        end
    end
end
