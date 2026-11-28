function summary = runDriverRuntimeBenchmark(options)
%RUNDRIVERRUNTIMEBENCHMARK Compare warm production-driver execution windows.
% Run after other comparison/planning jobs stop. Short runs do not qualify laps.
arguments
    options.OutputFolder (1,1) string = ""
    options.Track (1,1) string = "autocross"
    options.Drivers (1,:) string = ["reference_speed","ltv_mpc","adaptive_autocross"]
    options.DynamicsModels (1,:) string = ["7DOF","10DOF"]
    options.WarmupSeconds (1,1) double {mustBePositive} = 1
    options.DurationSeconds (1,1) double {mustBePositive} = 5
end
root=string(fileparts(fileparts(fileparts(mfilename('fullpath')))));
folder=options.OutputFolder;
if strlength(folder)==0
    folder=fullfile(root,'results','driver_comparison', ...
        'runtime_'+string(datetime('now','Format','yyyyMMdd_HHmmss')));
end
keys=strings(1,0);
for driver=options.Drivers
    for model=options.DynamicsModels
        keys(end+1)="smoke_"+options.Track+"_"+driver+"_"+model; %#ok<AGROW>
    end
end
runDriverTrackComparison(OutputFolder=folder,Tracks=options.Track, ...
    Drivers=options.Drivers,DynamicsModels=options.DynamicsModels, ...
    RunUnitTests=false,RunFullEvents=false,SmokeTracks=options.Track, ...
    SmokeDurationSeconds=options.WarmupSeconds,MaximumPlanningSeconds=Inf, ...
    RerunKeys=keys);
runDriverTrackComparison(OutputFolder=folder,Tracks=options.Track, ...
    Drivers=options.Drivers,DynamicsModels=options.DynamicsModels, ...
    RunUnitTests=false,RunFullEvents=false,SmokeTracks=options.Track, ...
    SmokeDurationSeconds=options.DurationSeconds,MaximumPlanningSeconds=Inf, ...
    RerunKeys=keys);
saved=load(fullfile(folder,'comparison_checkpoint.mat'),'rows');
rows=saved.rows;[~,latest]=unique(string({rows.Key}),'last');
summary=struct2table(rows(sort(latest)));
assert(height(summary)==numel(keys),'FSAE:DriverBenchmark:MissingCases', ...
    'Not every requested driver/plant pair produced a measurement.');
assert(all(summary.Passed),'FSAE:DriverBenchmark:InvalidRun', ...
    'Short-run signal or boundary qualification failed.');
assert(all(abs(summary.ExecutedSimulationSeconds-options.DurationSeconds)<=1e-6), ...
    'FSAE:DriverBenchmark:UnequalWindows','The measured simulation windows differ.');
summary.ExecutionSecondsPerSimulationSecond= ...
    summary.SolverExecutionSeconds./summary.ExecutedSimulationSeconds;
writetable(summary,fullfile(folder,'runtime_benchmark_summary.csv'));
save(fullfile(folder,'runtime_benchmark.mat'),'summary','options');
disp(summary(:,{'Driver','DynamicsModel','SolverExecutionSeconds', ...
    'ExecutedSimulationSeconds','ExecutionSecondsPerSimulationSecond','InitializationSeconds'}));
end
