function encoder = resolveRaceReplayEncoder(mode, ffmpegPath, resolution, options)
%RESOLVERACEREPLAYENCODER Probe available H.264 hardware encoders before rendering.
arguments
    mode (1, 1) string {mustBeMember(mode, ["auto", "gpu", "cpu", "nvidia", "intel", "amd"])} = "auto"
    ffmpegPath (1, 1) string = ""
    resolution (1, 2) double = [256, 256]
    options.ProcessStarter (1, 1) function_handle = @startRaceReplayProcess
end
encoder = struct("Name", "VideoWriter", "UsingGPU", false, ...
    "FFmpegPath", "", "FallbackReason", "");
if mode == "cpu", return; end
if ffmpegPath == ""
    root = fileparts(fileparts(fileparts(mfilename("fullpath"))));
    candidates = [string(fullfile(root, "tools", "ffmpeg", "bin", "ffmpeg.exe")), ...
        fullfile(string(strsplit(getenv('PATH'), pathsep)), "ffmpeg.exe")];
    found = find(isfile(candidates), 1);
    if ~isempty(found), ffmpegPath = candidates(found); end
end
try
    assert(ispc && isfile(ffmpegPath), "FSAE:Replay:FFmpegMissing", ...
        "GPU encoding needs a hardware-enabled ffmpeg.exe; set FFmpegPath or install tools/ffmpeg/bin/ffmpeg.exe.");
catch exception
    if mode ~= "auto", rethrow(exception); end
    encoder.FallbackReason = string(exception.message);
    return
end
switch mode
    case "nvidia", candidates = "h264_nvenc";
    case "intel", candidates = "h264_qsv";
    case "amd", candidates = "h264_amf";
    otherwise, candidates = ["h264_nvenc", "h264_qsv", "h264_amf"];
end
failures = strings(1, 0);
for name = candidates
    try
        probeEncoder(ffmpegPath, name, resolution, options.ProcessStarter);
        encoder.Name = name;
        encoder.UsingGPU = true;
        encoder.FFmpegPath = ffmpegPath;
        return
    catch exception
        failures(end + 1) = name + ": " + string(exception.message); %#ok<AGROW>
    end
end
encoder.FallbackReason = join(failures, newline);
if mode ~= "auto"
    error("FSAE:Replay:GPUUnavailable", "No requested hardware H.264 encoder is usable:\n%s", ...
        encoder.FallbackReason);
end
end

function probeEncoder(ffmpegPath, name, resolution, processStarter)
settings = raceReplayEncoderSettings(name);
[process, errorTask] = processStarter(ffmpegPath, ...
    ["-hide_banner", "-loglevel", "error", settings.DeviceArgs, "-f", "lavfi", "-i", ...
    string(sprintf('color=c=black:s=%dx%d:r=1', resolution)), "-frames:v", "1", ...
    settings.CodecArgs, "-f", "null", "-"]);
cleanup = onCleanup(@() releaseProbe(process));
assert(process.WaitForExit(10000), "FSAE:Replay:GPUProbeTimeout", ...
    "The hardware encoder probe did not complete within 10 seconds.");
assert(process.ExitCode == 0, "FSAE:Replay:GPUUnavailable", ...
    "Hardware encoder is unavailable: %s", char(errorTask.Result));
clear cleanup
end

function releaseProbe(process)
try
    if ~process.HasExited
        process.Kill();
        process.WaitForExit(5000);
    end
catch
end
try process.Dispose(); catch, end
end
