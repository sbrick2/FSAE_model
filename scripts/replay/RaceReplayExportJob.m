classdef RaceReplayExportJob < handle
    %RACEREPLAYEXPORTJOB Dedicated MATLAB process with progress and cancellation.
    %   job.wait() returns the export report or rethrows the worker error.
    %   job.cancel() requests cancellation; job.poll() refreshes observable state.
    properties (SetObservable, SetAccess = private)
        State (1, 1) string = "Queued"
        Progress = struct("Fraction", 0, "FrameCount", 0, "TotalFrames", 0, "Time", NaN)
        Report = []
        Error = struct([])
        ProgressReadError = struct([])
        CancellationReason (1, 1) string = ""
    end
    properties (SetAccess = private)
        Folder (1, 1) string = ""
        ProcessID (1, 1) double = NaN
    end
    properties (Access = private)
        Process
        ErrorTask
        OutputTask
    end
    methods
        function job = RaceReplayExportJob(data, filePath, options)
            arguments
                data (1, 1) struct
                filePath (1, 1) string
                options (1, 1) struct
            end
            assert(ispc, "FSAE:Replay:ProcessPlatform", "Background video export requires Windows.");
            % Resolve relative destinations before the worker changes directories.
            filePath = string(System.IO.Path.GetFullPath(char(filePath)));
            assert(options.Overwrite || ~isfile(filePath), ...
                "FSAE:Replay:VideoExists", "Output exists; explicitly enable Overwrite.");
            job.Folder = string(tempname);
            mkdir(job.Folder);
            try
                jobFile = fullfile(job.Folder, "job.mat");
                save(jobFile, "data", "filePath", "options", "-v7.3");
                scripts = string(fileparts(mfilename("fullpath")));
                command = "addpath('" + escapeMATLAB(scripts) + "');runRaceReplayExportJob('" + ...
                    escapeMATLAB(jobFile) + "')";
                executable = string(fullfile(matlabroot, "bin", "matlab.exe"));
                [job.Process, job.ErrorTask, job.OutputTask] = startRaceReplayProcess( ...
                    executable, ["-wait", "-nosplash", "-batch", command], RedirectOutput = true);
                job.ProcessID = double(job.Process.Id);
            catch exception
                if isfolder(job.Folder), rmdir(job.Folder, "s"); end
                rethrow(exception)
            end
        end

        function poll(job)
            if job.isDone(), return; end
            progressFile = fullfile(job.Folder, "progress.mat");
            if isfile(progressFile)
                job.readProgress(progressFile);
            end
            outcomeFile = fullfile(job.Folder, "outcome.mat");
            if isfile(outcomeFile)
                message = load(outcomeFile, "payload");
                job.Report = message.payload.Report;
                job.Error = message.payload.Error;
                if ~isempty(job.Error)
                    job.State = "Failed";
                elseif job.Report.Cancelled
                    job.State = "Cancelled";
                else
                    job.State = "Finished";
                end
            elseif job.Process.HasExited && ~isfile(outcomeFile)
                job.Error = struct("Identifier", "FSAE:Replay:WorkerExit", ...
                    "Message", "Background MATLAB exited without a report: " + ...
                    string(job.ErrorTask.Result) + " " + string(job.OutputTask.Result));
                job.State = "Failed";
            end
        end

        function value = isDone(job)
            value = any(job.State == ["Finished", "Cancelled", "Failed"]);
        end

        function cancel(job, reason)
            arguments
                job
                reason (1, 1) string = ""
            end
            if job.isDone(), return; end
            writeFlag(fullfile(job.Folder, "cancel"));
            if job.CancellationReason == "", job.CancellationReason = reason; end
            job.State = "Cancelling";
        end

        function report = wait(job, timeout)
            arguments
                job
                timeout (1, 1) double {mustBePositive} = Inf
            end
            clock = tic;
            while ~job.isDone()
                job.poll();
                assert(job.isDone() || toc(clock) < timeout, ...
                    "FSAE:Replay:JobWaitTimeout", "Export is still running; call cancel() to stop it.");
                if ~job.isDone(), pause(0.05); drawnow; end
            end
            if ~isempty(job.Error)
                error(char(job.Error.Identifier), "%s", job.Error.Message);
            end
            report = job.Report;
        end

        function delete(job)
            if job.Folder == "" || ~isfolder(job.Folder)
                if ~isempty(job.Process)
                    try job.Process.Dispose(); catch, end
                    job.Process = [];
                end
                return
            end
            if ~isempty(job.Process) && ~job.Process.HasExited && ~job.isDone()
                % Let the worker unwind figure/encoder resources and remove its
                % private directory. A forced kill would leave a partial MP4.
                writeFlag(fullfile(job.Folder, "dispose"));
                job.cancel();
            else
                if ~isempty(job.Process)
                    try
                        if ~job.Process.HasExited
                            job.Process.WaitForExit(2000);
                        end
                    catch
                    end
                end
                try
                    rmdir(job.Folder, "s");
                catch
                end
            end
            if ~isempty(job.Process)
                try job.Process.Dispose(); catch, end
                job.Process = [];
            end
        end
    end
    methods (Access = private)
        function readProgress(job, file)
            % Progress is advisory. A read conflict must not cancel rendering
            % or prevent us from checking the worker's terminal outcome.
            for attempt = 1:3
                try
                    message = load(file, "payload");
                    progress = message.payload;
                    assert(isstruct(progress) && isscalar(progress) && ...
                        all(isfield(progress, fieldnames(job.Progress))), ...
                        "FSAE:Replay:JobProgress", "Invalid background export progress message.");
                catch exception
                    job.ProgressReadError = struct("Identifier", string(exception.identifier), ...
                        "Message", string(exception.message));
                    if attempt < 3, pause(0.01); end
                    continue
                end
                job.Progress = progress;
                job.ProgressReadError = struct([]);
                if job.State ~= "Cancelling", job.State = "Running"; end
                return
            end
        end
    end
end

function value = escapeMATLAB(value)
value = replace(value, "'", "''");
end

function writeFlag(file)
handle = fopen(file, 'w');
assert(handle >= 0, "FSAE:Replay:JobCancel", "Cannot write cancellation marker.");
fclose(handle);
end
