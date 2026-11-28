function [track, dataInfo] = loadOrCreatePathTrackingImageTrack( ...
        trackName, imagePath, options)
%LOADORCREATEPATHTRACKINGIMAGETRACK Persist image-derived track geometry.

arguments
    trackName (1, 1) string
    imagePath (1, 1) string
    options.SampleDistance (1, 1) double {mustBePositive} = 0.5
    options.ExtractionProfile (1, 1) string {mustBeMember( ...
        options.ExtractionProfile, ["fsec_endurance", "generic"])} = ...
        "generic"
    options.UseSavedData (1, 1) logical = true
    options.DataFolder (1, 1) string = ""
end

if ~isfile(imagePath)
    if options.UseSavedData
        projectRoot = string(fileparts(fileparts(fileparts(mfilename("fullpath")))));
        dataFolder = options.DataFolder;
        if strlength(dataFolder) == 0
            dataFolder = fullfile(projectRoot, "trackdata");
        end
        nameToken = regexprep(lower(trackName), "[^0-9a-z]+", "_");
        dataFile = fullfile(dataFolder, nameToken + ".mat");
        if isfile(dataFile)
            saved = load(dataFile, "track", "metadata");
            if isSavedTrackMatch(saved, trackName, options.SampleDistance)
                track = finalizeFallbackTrack(saved.track, trackName, options.ExtractionProfile);
                dataInfo = struct( ...
                    "Enabled", true, ...
                    "Loaded", true, ...
                    "File", dataFile, ...
                    "Version", string(saved.metadata.Version), ...
                    "ParameterSignature", string(saved.metadata.ParameterSignature), ...
                    "SourceImageSHA256", "");
                return
            end
        end

        candidates = fullfile(projectRoot, "trackdata", nameToken + ".mat");
        if options.ExtractionProfile == "fsec_endurance"
            if nameToken == "autocross"
                candidates(end + 1) = fullfile(projectRoot, "trackdata", "endurance.mat");
            elseif nameToken == "endurance"
                candidates(end + 1) = fullfile(projectRoot, "trackdata", "autocross.mat");
            end
        end
        fallbackSaved = [];
        for cand = candidates
            if isfile(cand)
                s = load(cand, "track", "metadata");
                if isfield(s, "track") && isstruct(s.track) && isfield(s, "metadata") && isstruct(s.metadata)
                    if abs(s.track.SampleDistance - options.SampleDistance) <= 1e-9
                        fallbackSaved = s;
                        break
                    elseif isempty(fallbackSaved)
                        fallbackSaved = s;
                    end
                end
            end
        end
        if ~isempty(fallbackSaved)
            track = fallbackSaved.track;
            if abs(track.SampleDistance - options.SampleDistance) > 1e-9
                laneWidth = median(track.LeftHalfWidth + track.RightHalfWidth);
                resampled = makePathTrackingParametricTrack( ...
                    [track.X; track.X(1)], [track.Y; track.Y(1)], ...
                    options.SampleDistance, laneWidth, string(track.Name), true);
                resampled = orientPathTrackingClosedTrack(resampled, "counterclockwise");
                for fn = ["SourceDocument", "SourceTraceCoverage", "ExtractionSettings", "TraversalDirection", "EventUsage"]
                    if isfield(track, fn)
                        resampled.(fn) = track.(fn);
                    end
                end
                track = resampled;
            end
            track = finalizeFallbackTrack(track, trackName, options.ExtractionProfile);
            if ~isfolder(dataFolder)
                mkdir(dataFolder);
            end
            metadata = struct( ...
                "Version", string(fallbackSaved.metadata.Version), ...
                "TrackName", trackName, ...
                "ParameterSignature", sprintf("fallback;sample=%.17g", options.SampleDistance));
            save(dataFile, "track", "metadata", "-v7");
            dataInfo = struct( ...
                "Enabled", true, ...
                "Loaded", false, ...
                "File", dataFile, ...
                "Version", metadata.Version, ...
                "ParameterSignature", metadata.ParameterSignature, ...
                "SourceImageSHA256", "");
            return
        end
    end
    error("FSAE:TrackImageMissing", ...
        "Track image does not exist: %s", imagePath);
end
sourceHash = calculateFileSHA256(imagePath);
extraSignature = "";
if options.ExtractionProfile == "generic"
    trackScript = fullfile(fileparts(mfilename("fullpath")), "extractTrackFromImage.m");
    if isfile(trackScript)
        extraSignature = ";extractorSHA256=" + calculateFileSHA256(trackScript);
    end
end
parameterSignature = sprintf( ...
    "profile=%s;imageSHA256=%s;sample=%.17g;length=1000;laneWidth=3%s", ...
    options.ExtractionProfile, sourceHash, options.SampleDistance, extraSignature);
[track, dataInfo] = loadOrCreatePathTrackingTrackData( ...
    trackName, parameterSignature, ...
    @() buildImageTrack(imagePath, options.SampleDistance, ...
        options.ExtractionProfile, trackName), ...
    UseSavedData = options.UseSavedData, DataFolder = options.DataFolder);

% Identical image content may be loaded through a different path.
track.SourceImage = imagePath;
track.SourceImageSHA256 = sourceHash;
if trackName == "autocross" && options.ExtractionProfile == "fsec_endurance"
    track.Name = "HeFei";
end
dataInfo.SourceImageSHA256 = sourceHash;
end

function track = buildImageTrack(imagePath, sampleDistance, profile, trackName)
switch profile
    case "fsec_endurance"
        track = extractFsecEnduranceTrack(imagePath, ...
            SampleDistance = sampleDistance, ...
            TotalLength = 1000.0, LaneWidth = 3.0);
    case "generic"
        track = extractTrackFromImage(imagePath, ...
            SampleDistance = sampleDistance, ...
            TotalLength = 1000.0, LaneWidth = 3.0);
end
track = orientPathTrackingClosedTrack(track, "counterclockwise");
if trackName == "autocross" && profile == "fsec_endurance"
    track.Name = "HeFei";
end
end

function ok = isSavedTrackMatch(saved, trackName, sampleDistance)
ok = isfield(saved, "track") && isstruct(saved.track) && ...
    isfield(saved, "metadata") && isstruct(saved.metadata) && ...
    isfield(saved.metadata, "TrackName") && ...
    string(saved.metadata.TrackName) == trackName && ...
    isfield(saved.track, "SampleDistance") && ...
    abs(saved.track.SampleDistance - sampleDistance) <= 1e-9;
end

function track = finalizeFallbackTrack(track, trackName, extractionProfile)
track.SourceImage = "";
if trackName == "autocross" && extractionProfile == "fsec_endurance"
    track.Name = "HeFei";
end
end

function digest = calculateFileSHA256(filePath)
fileID = fopen(filePath, "rb");
assert(fileID >= 0, "FSAE:TrackImageUnreadable", ...
    "Unable to read track image: %s", filePath);
cleanup = onCleanup(@() fclose(fileID));
messageDigest = java.security.MessageDigest.getInstance("SHA-256");
while ~feof(fileID)
    bytes = fread(fileID, 1024 * 1024, "*uint8");
    if ~isempty(bytes)
        messageDigest.update(bytes);
    end
end
rawDigest = typecast(messageDigest.digest(), "uint8");
digest = upper(string(reshape(dec2hex(rawDigest, 2).', 1, [])));
clear cleanup
end
