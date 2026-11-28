function name = makeSimulationResultFileStem(method, track, fallbackName, savedAt)
%MAKESIMULATIONRESULTFILESTEM Build Method-TrackName-SaveTime in Shanghai time.

arguments
    method (1, 1) string
    track (1, 1) struct
    fallbackName (1, 1) string = "track"
    savedAt (1, 1) datetime = datetime("now", TimeZone = "Asia/Shanghai")
end

savedAt.TimeZone = "Asia/Shanghai";
savedAt.Format = "yyyyMMdd_HHmmss_SSS";
name = method + "-" + makeTrackResultFileToken(track, fallbackName) + ...
    "-" + string(savedAt);
end
