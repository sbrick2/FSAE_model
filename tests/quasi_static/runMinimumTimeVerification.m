function summary = runMinimumTimeVerification(options)
%RUNMINIMUMTIMEVERIFICATION Full production events after planner changes.
% Each case must complete with the standard 10DOF plant and pass the physical
% qualification gates. Failed cases and their diagnostic outputs are saved.
arguments
    options.Tracks (1,:) string = ["acceleration","skidpad","autocross","fsg2026","endurance"]
    options.SampleDistance (1,1) double {mustBePositive} = 0.1
    options.OutputFolder (1,1) string = ""
    options.MaximumPlanningSeconds (1,1) double {mustBePositive} = Inf
end
summary=runDriverTrackComparison(Tracks=options.Tracks,Drivers="adaptive_autocross", ...
    DynamicsModels="10DOF",OutputFolder=options.OutputFolder, ...
    RunUnitTests=false,RunSmokeTests=false,SampleDistance=options.SampleDistance, ...
    MaximumPlanningSeconds=options.MaximumPlanningSeconds);
% Retain the runner's diagnostic history on disk, but qualify the latest
% full attempt for each requested case when resuming an earlier run.
requested=ismember(summary.Track,options.Tracks) & summary.Phase=="full" & ...
    summary.Driver=="adaptive_autocross" & summary.DynamicsModel=="10DOF";
summary=summary(requested,:);
[~,latest]=unique(summary.Key,'last');summary=summary(latest,:);
assert(height(summary)==numel(unique(options.Tracks)), ...
    'FSAE:MinimumTimeVerification:MissingCase','A requested event result is missing.');
assert(all(summary.Completed),'FSAE:MinimumTimeVerification:Incomplete', ...
    'One or more complete event simulations did not finish.');
assert(all(summary.Passed),'FSAE:MinimumTimeVerification:Qualification', ...
    'One or more complete events failed physical qualification.');
end
