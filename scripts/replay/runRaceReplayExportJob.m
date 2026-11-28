function runRaceReplayExportJob(jobFile)
%RUNRACEREPLAYEXPORTJOB Entry point in the dedicated MATLAB process.
folder = string(fileparts(jobFile));
cleanup = onCleanup(@() cleanDetachedJob(folder));
try
    job = load(jobFile);
    lastProgress = tic;
    args = namedargs2cell(job.options);
    report = exportRaceReplayVideo(job.data, job.filePath, args{:}, ...
        CancelFcn = @() isfile(fullfile(folder, "cancel")), ...
        ProgressFcn = @sendProgress);
    payload = struct("Report", report, "Error", struct([]));
catch exception
    payload = struct("Report", [], "Error", struct("Identifier", ...
        string(exception.identifier), "Message", string(exception.message)));
end
writeRaceReplayJobMessage(folder, "outcome", payload);
clear cleanup

    function sendProgress(progress)
        if toc(lastProgress) >= 0.2 || progress.Fraction == 1
            writeRaceReplayJobMessage(folder, "progress", progress);
            lastProgress = tic;
        end
    end
end

function cleanDetachedJob(folder)
if isfile(fullfile(folder, "dispose"))
    try
        rmdir(folder, "s");
    catch
        % The owner can still be releasing a message file handle.
    end
end
end
