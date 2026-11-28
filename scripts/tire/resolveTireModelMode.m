function [modelName, modelMode] = resolveTireModelMode(input)
%RESOLVETIREMODELMODE Map between tire ModelMode uint8 codes and canonical names.
%   [MODELNAME, MODELMODE] = RESOLVETIREMODELMODE(INPUT) accepts either an
%   integer mode code (0..3) or a tire model name ("simple", "mf62",
%   "ttc_map", "mf62_relaxation") and returns the canonical lowercase string
%   and uint8 mode code.

arguments
    input
end

names = ["simple", "mf62", "ttc_map", "mf62_relaxation"];
if isnumeric(input) && isscalar(input) && isfinite(input) && ...
        input == floor(input) && input >= 0 && input <= 3
    modelMode = uint8(input);
    modelName = names(double(modelMode) + 1);
    return
end

if (isstring(input) || ischar(input)) && isscalar(string(input))
    key = lower(strtrim(string(input)));
    switch key
        case {"simple", "tiresimple"}
            index = 1;
        case {"mf62", "tiremf62"}
            index = 2;
        case {"ttc_map", "tirettcmap"}
            index = 3;
        case {"mf62_relaxation", "tiremf62relaxation"}
            index = 4;
        otherwise
            error("FSAE:TireModel:InvalidMode", ...
                "Unsupported tire model '%s'.", key);
    end
    modelMode = uint8(index - 1);
    modelName = names(index);
    return
end

error("FSAE:TireModel:InvalidMode", ...
    "Tire model mode must be an integer 0..3 or a valid model name.");
end
