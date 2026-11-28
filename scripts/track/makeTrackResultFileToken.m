function name = makeTrackResultFileToken(track, fallbackName)
%MAKETRACKRESULTFILETOKEN Preserve the track name in saved result filenames.
%   Only characters forbidden in Windows paths and trailing dots/spaces are
%   replaced or removed. Legacy tracks without Name use FALLBACKNAME.

arguments
    track (1, 1) struct
    fallbackName (1, 1) string = "track"
end

name = fallbackName;
if isfield(track, "Name") && (ischar(track.Name) || isstring(track.Name))
    candidate = string(track.Name);
    if isscalar(candidate) && ~ismissing(candidate) && strlength(strtrim(candidate)) > 0
        name = candidate;
    end
end
name = string(regexprep(char(name), '[<>:"/\\|?*\x00-\x1F]', "_"));
name = regexprep(name, "[. ]+$", "");
if strlength(name) == 0
    name = "track";
end
end
