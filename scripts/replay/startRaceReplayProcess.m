function [process, errorTask, outputTask] = startRaceReplayProcess(executable, argumentsList, options)
%STARTRACEREPLAYPROCESS Start a hidden process without a command shell.
arguments
    executable (1, 1) string
    argumentsList (1, :) string
    options.RedirectInput (1, 1) logical = false
    options.RedirectError (1, 1) logical = true
    options.RedirectOutput (1, 1) logical = false
end
assert(ispc, "FSAE:Replay:ProcessPlatform", "Background video export requires Windows.");
info = System.Diagnostics.ProcessStartInfo;
info.FileName = char(executable);
quoted = arrayfun(@quoteArgument, argumentsList);
info.Arguments = char(join(quoted, " "));
info.UseShellExecute = false;
info.CreateNoWindow = true;
info.WindowStyle = System.Diagnostics.ProcessWindowStyle.Hidden;
info.RedirectStandardInput = options.RedirectInput;
info.RedirectStandardError = options.RedirectError;
info.RedirectStandardOutput = options.RedirectOutput;
process = System.Diagnostics.Process;
process.StartInfo = info;
assert(process.Start(), "FSAE:Replay:ProcessStart", "Could not start %s.", executable);
errorTask = [];
outputTask = [];
if options.RedirectError
    % Drain stderr asynchronously so a full pipe cannot block the encoder.
    errorTask = process.StandardError.ReadToEndAsync();
end
if options.RedirectOutput
    outputTask = process.StandardOutput.ReadToEndAsync();
end
end

function quoted = quoteArgument(value)
% Windows CommandLineToArgvW escaping, including quotes and trailing slashes.
value = regexprep(char(value), '(\\*)"', '$1$1\\"');
value = regexprep(value, '(\\+)$', '$1$1');
quoted = """" + string(value) + """";
end
