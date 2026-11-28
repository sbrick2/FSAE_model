function audit=auditDriverTrackComparison(folder)
%AUDITDRIVERTRACKCOMPARISON Recheck every requested case from its saved signals.
arguments
    folder (1,1) string
end
saved=load(fullfile(folder,'comparison_checkpoint.mat'),'rows','options');
rows=saved.rows;[~,latest]=unique(string({rows.Key}),'last');rows=rows(sort(latest));
records=struct([]);
for track=saved.options.Tracks
    for driver=saved.options.Drivers
        for model=saved.options.DynamicsModels
            key="full_"+track+"_"+driver+"_"+model;
            entry=struct('Key',key,'ResultFile',"",'Verified',false, ...
                'ConfigurationMatches',false,'RawQualified',false,'SignalsValid',false, ...
                'TimingValid',false,'TimingMatches',false,'FinishDistanceValid',false, ...
                'ArchitectureMatches',false,'OriginalQualificationPassed',false, ...
                'RecordedTime',NaN,'RecomputedTime',NaN,'FailedChecks',"",'Error',"");
            found=find(string({rows.Key})==key,1);
            if isempty(found) || strlength(rows(found).ResultFile)==0 || ~isfile(rows(found).ResultFile)
                entry.Error="Saved full-event result is missing.";
            else
                entry.ResultFile=rows(found).ResultFile;
                try
                    loaded=load(entry.ResultFile,'result');r=loaded.result;
                    required=resolveLapModelSelection(struct( ...
                        'Vehicle',struct('DynamicsModel',model),'Driver',struct('Model',driver)));
                    entry.ConfigurationMatches=string(r.Config.Track.Name)==track && ...
                        string(r.Config.Driver.Model)==driver && string(r.Config.Vehicle.DynamicsModel)==model && ...
                        string(r.Config.Vehicle.TopModel)==required.TopModel && ...
                        string(r.Config.Vehicle.PlantModel)==required.PlantModel && ...
                        string(r.Config.Vehicle.CoreModel)==required.CoreModel && ...
                        string(r.Config.Vehicle.TireModel)=="mf62" && r.Config.Vehicle.UseSuspensionKinematics && ...
                        string(r.Config.Simulation.SolverProfile)=="standard" && r.Config.Simulation.OutputDecimation==1;
                    entry.RawQualified=r.Meta.Valid && r.Meta.Completed && ~r.Meta.UserAborted;
                    entry.SignalsValid=isempty(r.Meta.MissingSignals) && isempty(r.Meta.NonFiniteSignals) && ...
                        isempty(r.Meta.DimensionIssues) && all(isfinite(r.Time)) && all(diff(r.Time)>0);
                    scenario=struct('Track',r.Meta.Replay.Track,'Event',r.Meta.Event, ...
                        'NumberOfLaps',r.Config.Track.NumberOfLaps);
                    timing=calculateLapSimulationEventMetric(r,scenario);
                    entry.TimingValid=timing.IsValid;
                    entry.RecordedTime=r.Metrics.LapTime;entry.RecomputedTime=timing.Time;
                    entry.TimingMatches=timing.IsValid && isfinite(entry.RecordedTime) && ...
                        abs(entry.RecordedTime-entry.RecomputedTime)<=1e-6;
                    entry.FinishDistanceValid=isLapSimulationComplete(r,scenario);
                    if scenario.Track.IsClosed
                        entry.FinishDistanceValid=entry.FinishDistanceValid && ...
                            r.Track.EventDistance(end)>=scenario.Track.Length*scenario.NumberOfLaps-1e-3;
                    else
                        % Open skidpad distance ends at the last sampled station;
                        % completion uses the physical gate beyond that station.
                        gate=resolveLapFinishGate(scenario.Track);
                        offset=[r.Vehicle.X(end),r.Vehicle.Y(end)]-gate.Point;
                        entry.FinishDistanceValid=gate.Valid && dot(offset,gate.Tangent)>=-1e-6 && ...
                            abs(dot(offset,gate.Normal))<=gate.HalfWidth+1e-6;
                    end
                    switch driver
                        case "adaptive_autocross"
                            entry.ArchitectureMatches=string(r.Meta.DriverArchitecture)=="mechanical_nmpc_v2" && ...
                                r.Meta.MinimumTimePlanUsed && ~r.Meta.GGVSpeedCeilingUsed && ...
                                r.Meta.RacingLine.IntegrationMeshValid;
                            qualification=validateAdaptiveAutocrossResult(r,ThrowOnFailure=false);
                        case "ltv_mpc"
                            entry.ArchitectureMatches=string(r.Meta.DriverArchitecture)=="low_order_ltv_mpc_v1" && ...
                                ~r.Meta.MinimumTimePlanUsed && r.Meta.GGVSpeedCeilingUsed && ~r.Meta.RacingLineUsed;
                            qualification=validateReferenceSpeedResult(r,ThrowOnFailure=false);
                        otherwise
                            entry.ArchitectureMatches=string(r.Meta.SpeedControlMode)=="reference_speed" && ...
                                r.Meta.ReferenceSpeedUsed;
                            qualification=validateReferenceSpeedResult(r,ThrowOnFailure=false);
                    end
                    entry.OriginalQualificationPassed=qualification.Passed;
                    entry.FailedChecks=strjoin(string(qualification.FailedChecks),', ');
                    entry.Verified=entry.ConfigurationMatches && entry.RawQualified && entry.SignalsValid && ...
                        entry.TimingValid && entry.TimingMatches && entry.FinishDistanceValid && ...
                        entry.ArchitectureMatches && entry.OriginalQualificationPassed;
                catch exception
                    entry.Error=string(exception.message);
                end
            end
            if isempty(records)
                records=entry;
            else
                records(end+1)=entry; %#ok<AGROW>
            end
        end
    end
end
audit=struct2table(records);
writetable(audit,fullfile(folder,'qualification_audit.csv'));
auditOptions=saved.options;
save(fullfile(folder,'qualification_audit.mat'),'audit','auditOptions');
end
