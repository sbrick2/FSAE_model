function files = findLapSimulationResultFiles(resultRoot)
%FINDLAPSIMULATIONRESULTFILES Find current and historical time-domain results.
%   Raw output uses TimeDomainRaw and is excluded from the result inventory.

arguments
    resultRoot (1, 1) string
end

files = [ ...
    dir(fullfile(resultRoot, "**", "TimeDomain-*.mat")); ...
    dir(fullfile(resultRoot, "**", "lap_simulation_result*.mat"))];
end
