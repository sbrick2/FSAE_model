function [key, signatureJson] = createGGVCacheSignature(config, generation, options)
%CREATEGGVCACHESIGNATURE Include algorithm contents in the GGV cache identity.
arguments
    config (1, 1) struct
    generation (1, 1) struct
    options.ProjectRoot (1, 1) string = string(fileparts(fileparts(fileparts(mfilename("fullpath")))))
end
source = fingerprintSimulationFiles(options.ProjectRoot, ["scripts/**/*.m"; "suspension_geometry/*.m"]);
signature = struct("SchemaVersion", "FSAE_GGV_SPEED_PLANNER_V2", ...
    "Configuration", config, "Generation", generation, ...
    "AlgorithmSHA256", source.SHA256, "MATLABVersion", string(version));
signatureJson = string(jsonencode(signature, ConvertInfAndNaN = false));
digest = java.security.MessageDigest.getInstance("SHA-256");
digest.update(unicode2native(char(signatureJson), "UTF-8"));
bytes = typecast(int8(digest.digest()), "uint8");
key = lower(string(reshape(dec2hex(bytes, 2).', 1, [])));
end
