classdef (Hidden, Sealed) VehicleParameters
    %VEHICLEPARAMETERS 车辆参数目录、编辑校验及保存。
    % 内部模块：由 FSAESimulationApp 保存状态并提供公开接口。

    methods (Static)
        function changes = buildVehicleParameterChanges(app)
            %BUILDVEHICLEPARAMETERCHANGES 返回已修改且通过校验的参数。
            changeMask = fsaeApp.VehicleParameters.vehicleParameterChangeMask(app);
            changes = app.VehicleParameterCatalog(changeMask, ...
                ["Path", "Value"]);
            for row = 1:height(changes)
                catalogRow = app.VehicleParameterCatalog( ...
                    app.VehicleParameterCatalog.Path == changes.Path(row), :);
                fsaeApp.VehicleParameters.validateVehicleParameterValue(app, ...
                    catalogRow, changes.Value(row));
            end
        end

        function createVehicleParameterModule(app, parentTab)
            rootGrid = uigridlayout(parentTab, [5, 1]);
            rootGrid.RowHeight = {54, 42, '1x', 104, 44};
            rootGrid.Padding = [14, 12, 14, 12];
            rootGrid.RowSpacing = 8;

            titleGrid = uigridlayout(rootGrid, [1, 2]);
            titleGrid.Layout.Row = 1;
            titleGrid.ColumnWidth = {'1x', 420};
            titleGrid.Padding = [0, 0, 0, 0];
            titleLabel = uilabel(titleGrid, ...
                "Text", "车辆参数调整", ...
                "FontSize", 20, ...
                "FontWeight", "bold", ...
                "FontColor", [0.02, 0.25, 0.48]);
            titleLabel.Layout.Column = 1;
            hintLabel = uilabel(titleGrid, ...
                "Text", "修改先保留在界面中，点击“保存到数据字典”后才会生效。", ...
                "HorizontalAlignment", "right", ...
                "FontColor", [0.38, 0.42, 0.47]);
            hintLabel.Layout.Column = 2;

            filterGrid = uigridlayout(rootGrid, [1, 5]);
            filterGrid.Layout.Row = 2;
            filterGrid.ColumnWidth = {72, 210, 72, '1x', 170};
            filterGrid.Padding = [0, 0, 0, 0];
            uilabel(filterGrid, "Text", "参数分类", ...
                "HorizontalAlignment", "right");
            app.VehicleParameterGroupDropDown = uidropdown(filterGrid, ...
                "Items", {'全部参数'}, ...
                "ItemsData", {'all'}, ...
                "Value", 'all', ...
                "ValueChangedFcn", ...
                @(~, ~) fsaeApp.VehicleParameters.refreshVehicleParameterTable(app));
            uilabel(filterGrid, "Text", "搜索", ...
                "HorizontalAlignment", "right");
            app.VehicleParameterSearchField = uieditfield(filterGrid, ...
                "text", ...
                "Placeholder", "参数名、字段路径、来源或说明", ...
                "ValueChangedFcn", ...
                @(~, ~) fsaeApp.VehicleParameters.refreshVehicleParameterTable(app));
            app.VehicleParameterCountLabel = uilabel(filterGrid, ...
                "Text", "正在读取参数…", ...
                "HorizontalAlignment", "right", ...
                "FontColor", [0.10, 0.36, 0.56]);

            app.VehicleParameterTable = uitable(rootGrid, ...
                "ColumnName", {'分类', '参数名', '字段路径', '当前值', ...
                    '单位', '下限', '上限', '来源', '置信度', '占位', '说明'}, ...
                "ColumnEditable", [false, false, false, true, false, ...
                    false, false, false, false, false, false], ...
                "ColumnWidth", {'auto', 'auto', 'auto', 'auto', ...
                    'auto', 'auto', 'auto', 'auto', 'auto', 'auto', ...
                    '1x'}, ...
                "CellEditCallback", ...
                @(~, event) fsaeApp.VehicleParameters.editVehicleParameter(app, event), ...
                "CellSelectionCallback", ...
                @(~, event) fsaeApp.VehicleParameters.selectVehicleParameter(app, event));
            app.VehicleParameterTable.Layout.Row = 3;

            app.VehicleParameterDetailsArea = uitextarea(rootGrid, ...
                "Editable", "off", ...
                "Value", {'选择参数可查看来源、边界与说明。'}, ...
                "FontName", "Consolas");
            app.VehicleParameterDetailsArea.Layout.Row = 4;

            actionGrid = uigridlayout(rootGrid, [1, 4]);
            actionGrid.Layout.Row = 5;
            actionGrid.ColumnWidth = {'1x', 150, 150, 190};
            actionGrid.Padding = [0, 0, 0, 0];
            app.VehicleParameterStatusLabel = uilabel(actionGrid, ...
                "Text", "正在读取 VehicleData.sldd…", ...
                "FontColor", [0.18, 0.24, 0.31]);
            app.VehicleParameterRefreshButton = uibutton(actionGrid, ...
                "push", ...
                "Text", "重新读取字典", ...
                "ButtonPushedFcn", ...
                @(~, ~) fsaeApp.VehicleParameters.loadVehicleParameterCatalog(app));
            app.VehicleParameterRevertButton = uibutton(actionGrid, ...
                "push", ...
                "Text", "撤销未保存修改", ...
                "Enable", "off", ...
                "ButtonPushedFcn", ...
                @(~, ~) fsaeApp.VehicleParameters.revertVehicleParameterEdits(app));
            app.VehicleParameterSaveButton = uibutton(actionGrid, ...
                "push", ...
                "Text", "保存到数据字典", ...
                "Enable", "off", ...
                "FontWeight", "bold", ...
                "FontColor", [1, 1, 1], ...
                "BackgroundColor", [0.00, 0.42, 0.72], ...
                "ButtonPushedFcn", ...
                @(~, ~) fsaeApp.VehicleParameters.saveVehicleParameterEdits(app));

            fsaeApp.VehicleParameters.loadVehicleParameterCatalog(app);
        end

        function preservedCount = syncVehicleParameterCatalogPreservingEdits(app)
            changeMask = fsaeApp.VehicleParameters.vehicleParameterChangeMask(app);
            if isempty(app.VehicleParameterCatalog) || ~any(changeMask)
                fsaeApp.VehicleParameters.loadVehicleParameterCatalog(app);
                preservedCount = 0;
                return
            end
            pendingEdits = app.VehicleParameterCatalog(changeMask, ["Path", "Value"]);
            catalog = listVehicleParameters(app.ProjectRoot);
            app.OriginalVehicleParameterCatalog = catalog;
            preservedCount = 0;
            for row = 1:height(pendingEdits)
                match = find(catalog.Path == pendingEdits.Path(row), 1);
                if ~isempty(match)
                    catalog.Value(match) = pendingEdits.Value(row);
                    preservedCount = preservedCount + 1;
                end
            end
            app.VehicleParameterCatalog = catalog;
            fsaeApp.VehicleParameters.refreshVehicleParameterTable(app);
            fsaeApp.VehicleParameters.updateVehicleParameterDirtyState(app);
        end

        function loadVehicleParameterCatalog(app)
            catalog = listVehicleParameters(app.ProjectRoot);
            app.VehicleParameterCatalog = catalog;
            app.OriginalVehicleParameterCatalog = catalog;

            [groups, firstRows] = unique(catalog.Group, "stable");
            groupItems = ["全部参数"; ...
                catalog.GroupLabel(firstRows) + " | " + groups];
            groupData = ["all"; groups];
            app.VehicleParameterGroupDropDown.Items = cellstr(groupItems);
            app.VehicleParameterGroupDropDown.ItemsData = cellstr(groupData);
            app.VehicleParameterGroupDropDown.Value = 'all';
            app.VehicleParameterSearchField.Value = '';
            fsaeApp.VehicleParameters.refreshVehicleParameterTable(app);
            app.VehicleParameterStatusLabel.Text = char(sprintf( ...
                "已从 VehicleData.sldd 读取 %d 个可调整标量参数。", ...
                height(catalog)));
            app.VehicleParameterStatusLabel.FontColor = [0.10, 0.36, 0.56];
            fsaeApp.VehicleParameters.updateVehicleParameterDirtyState(app);
        end

        function refreshVehicleParameterTable(app)
            catalog = app.VehicleParameterCatalog;
            if isempty(catalog)
                app.VehicleParameterTable.Data = table();
                app.VehicleParameterCountLabel.Text = '显示 0 项';
                return
            end

            selectedGroup = string( ...
                app.VehicleParameterGroupDropDown.Value);
            mask = true(height(catalog), 1);
            if selectedGroup ~= "all"
                mask = mask & catalog.Group == selectedGroup;
            end

            query = lower(strtrim(string( ...
                app.VehicleParameterSearchField.Value)));
            if strlength(query) > 0
                searchableText = lower(catalog.GroupLabel + " " + ...
                    catalog.Name + " " + catalog.Path + " " + ...
                    catalog.Source + " " + catalog.Notes);
                mask = mask & contains(searchableText, query);
            end

            app.VehicleParameterTable.Data = catalog(mask, ...
                ["GroupLabel", "Name", "Path", "Value", "Unit", ...
                "LowerBound", "UpperBound", "Source", "Confidence", ...
                "IsPlaceholder", "Notes"]);
            app.VehicleParameterCountLabel.Text = char(sprintf( ...
                "显示 %d / %d 项", nnz(mask), height(catalog)));
        end

        function editVehicleParameter(app, event)
            if isempty(event.Indices) || event.Indices(2) ~= 4
                return
            end
            view = app.VehicleParameterTable.Data;
            path = string(view.Path(event.Indices(1)));
            catalogRowIndex = find( ...
                app.VehicleParameterCatalog.Path == path, 1);
            catalogRow = app.VehicleParameterCatalog(catalogRowIndex, :);
            try
                fsaeApp.VehicleParameters.validateVehicleParameterValue(app, catalogRow, event.NewData);
            catch exception
                fsaeApp.VehicleParameters.refreshVehicleParameterTable(app);
                app.VehicleParameterStatusLabel.Text = char( ...
                    "修改无效：" + string(exception.message));
                app.VehicleParameterStatusLabel.FontColor = [0.72, 0.16, 0.12];
                return
            end

            app.VehicleParameterCatalog.Value(catalogRowIndex) = ...
                double(event.NewData);
            fsaeApp.VehicleParameters.refreshVehicleParameterTable(app);
            fsaeApp.VehicleParameters.updateVehicleParameterDirtyState(app);
        end

        function selectVehicleParameter(app, event)
            if isempty(event.Indices) || ...
                    isempty(app.VehicleParameterTable.Data)
                return
            end
            row = event.Indices(1, 1);
            view = app.VehicleParameterTable.Data;
            catalogRow = app.VehicleParameterCatalog( ...
                app.VehicleParameterCatalog.Path == string(view.Path(row)), :);
            lowerText = fsaeApp.VehicleParameters.vehicleParameterBoundText(app, ...
                catalogRow.LowerBound);
            upperText = fsaeApp.VehicleParameters.vehicleParameterBoundText(app, ...
                catalogRow.UpperBound);
            app.VehicleParameterDetailsArea.Value = {
                char("字段：" + catalogRow.Path)
                char("当前值：" + string(catalogRow.Value) + ...
                    " " + catalogRow.Unit)
                char("允许范围：[" + lowerText + ", " + upperText + "]")
                char("来源：" + catalogRow.Source + ...
                    "；置信度：" + catalogRow.Confidence)
                char("说明：" + catalogRow.Notes)};
        end

        function revertVehicleParameterEdits(app)
            app.VehicleParameterCatalog = ...
                app.OriginalVehicleParameterCatalog;
            fsaeApp.VehicleParameters.refreshVehicleParameterTable(app);
            fsaeApp.VehicleParameters.updateVehicleParameterDirtyState(app);
            app.VehicleParameterStatusLabel.Text = '已撤销所有未保存修改。';
            app.VehicleParameterStatusLabel.FontColor = [0.10, 0.36, 0.56];
        end

        function saveVehicleParameterEdits(app)
            if app.IsRunning
                app.VehicleParameterStatusLabel.Text = '仿真运行期间不能保存车辆参数。';
                app.VehicleParameterStatusLabel.FontColor = [0.72, 0.16, 0.12];
                return
            end
            try
                changes = app.buildVehicleParameterChanges();
                if isempty(changes)
                    app.VehicleParameterStatusLabel.Text = '没有需要保存的修改。';
                    return
                end
                receipt = updateVehicleParameters(changes, ...
                    ProjectRoot = app.ProjectRoot);
                app.QuasiSweepCatalog = table();
                fsaeApp.VehicleParameters.loadVehicleParameterCatalog(app);
                if ~isempty(app.TireModelApp) && isvalid(app.TireModelApp)
                    app.TireModelApp.setModel(string(app.TireDropDown.Value));
                end
                app.VehicleParameterStatusLabel.Text = char(sprintf( ...
                    "已保存 %d 项修改；备份位于 %s", ...
                    receipt.ChangedCount, receipt.BackupPath));
                app.VehicleParameterDetailsArea.Value = {
                    '参数修改已写入 VehicleData.sldd。'
                    char("备份：" + receipt.BackupPath)};
            catch exception
                app.VehicleParameterStatusLabel.Text = char( ...
                    "保存失败：" + string(exception.message));
                app.VehicleParameterStatusLabel.FontColor = [0.72, 0.16, 0.12];
                uialert(app.UIFigure, exception.message, "车辆参数保存失败");
            end
        end

        function updateVehicleParameterDirtyState(app)
            changedCount = nnz(fsaeApp.VehicleParameters.vehicleParameterChangeMask(app));
            hasChanges = changedCount > 0;
            enableState = "off";
            if hasChanges
                enableState = "on";
            end
            app.VehicleParameterSaveButton.Enable = enableState;
            app.VehicleParameterRevertButton.Enable = enableState;
            if hasChanges
                app.VehicleParameterStatusLabel.Text = char(sprintf( ...
                    "已修改 %d 项，尚未写入数据字典。", changedCount));
                app.VehicleParameterStatusLabel.FontColor = [0.78, 0.42, 0.06];
            end
        end

        function mask = vehicleParameterChangeMask(app)
            if isempty(app.VehicleParameterCatalog) || ...
                    isempty(app.OriginalVehicleParameterCatalog)
                mask = false(0, 1);
                return
            end
            currentValues = app.VehicleParameterCatalog.Value;
            originalValues = app.OriginalVehicleParameterCatalog.Value;
            mask = ~(currentValues == originalValues | ...
                (isnan(currentValues) & isnan(originalValues)));
        end

        function validateVehicleParameterValue(~, catalogRow, value)
            assert(isnumeric(value) && isreal(value) && isscalar(value) && ...
                isfinite(value), "FSAE:VehicleParameters:NonFiniteValue", ...
                "%s 必须是有限实数。", catalogRow.Path);
            assert(~isfinite(catalogRow.LowerBound) || ...
                value >= catalogRow.LowerBound, ...
                "FSAE:VehicleParameters:BelowLowerBound", ...
                "%s 不能小于下限 %.6g。", ...
                catalogRow.Path, catalogRow.LowerBound);
            assert(~isfinite(catalogRow.UpperBound) || ...
                value <= catalogRow.UpperBound, ...
                "FSAE:VehicleParameters:AboveUpperBound", ...
                "%s 不能大于上限 %.6g。", ...
                catalogRow.Path, catalogRow.UpperBound);
        end

        function textValue = vehicleParameterBoundText(~, value)
            if isfinite(value)
                textValue = string(sprintf("%.6g", value));
            else
                textValue = "未指定";
            end
        end
    end
end
