function fingerprint = fingerprintSimulationFiles(projectRoot, patterns)
%FINGERPRINTSIMULATIONFILES Hash source/input contents using relative paths.
%   PATTERNS accepts files and dir wildcards. Missing explicit files remain
%   in the manifest, so adding or removing an input changes the fingerprint.
arguments
    projectRoot (1, 1) string
    patterns (:, 1) string
end
files = struct("Path", {}, "Exists", {}, "SHA256", {});
for pattern = patterns.'
    location = fullfile(projectRoot, pattern);
    if java.io.File(char(pattern)).isAbsolute()
        location = pattern;
    end
    matches = dir(location);
    matches = matches(~[matches.isdir]);
    if isempty(matches) && ~contains(pattern, ["*", "?"])
        relative = normalizeManifestPath(pattern, projectRoot);
        files(end + 1) = struct("Path", relative, ...
            "Exists", false, "SHA256", ""); %#ok<AGROW>
    end
    for index = 1:numel(matches)
        path = string(fullfile(matches(index).folder, matches(index).name));
        relative = normalizeManifestPath(path, projectRoot);
        files(end + 1) = struct("Path", relative, ...
            "Exists", true, "SHA256", hashFile(path)); %#ok<AGROW>
    end
end
if ~isempty(files)
    [~, order] = unique(string({files.Path}), "sorted");
    files = files(order);
end
fingerprint = struct("Algorithm", "SHA-256", "Files", files, ...
    "SHA256", hashBytes(unicode2native(jsonencode(files), "UTF-8")));
end

function relative = normalizeManifestPath(filePath, projectRoot)
normalizedFile = replace(string(filePath), "\", "/");
normalizedRoot = strip(replace(string(projectRoot), "\", "/"), "right", "/");
if startsWith(normalizedFile, normalizedRoot + "/", IgnoreCase = ispc)
    relative = extractAfter(normalizedFile, strlength(normalizedRoot) + 1);
elseif strcmpi(normalizedFile, normalizedRoot)
    relative = "";
elseif java.io.File(char(filePath)).isAbsolute()
    [~, name, ext] = fileparts(char(filePath));
    relative = "<external>/" + string(name) + string(ext);
else
    relative = normalizedFile;
end
end

function value = hashFile(path)
fid = fopen(path, "rb");
assert(fid >= 0, "FSAE:Provenance:ReadFile", "Cannot read %s.", path);
cleanup = onCleanup(@() fclose(fid));
digest = java.security.MessageDigest.getInstance("SHA-256");
while ~feof(fid)
    digest.update(fread(fid, 1048576, "*uint8"));
end
value = digestText(digest);
end

function value = hashBytes(bytes)
digest = java.security.MessageDigest.getInstance("SHA-256");
digest.update(bytes);
value = digestText(digest);
end

function value = digestText(digest)
bytes = typecast(int8(digest.digest()), "uint8");
value = lower(string(reshape(dec2hex(bytes, 2).', 1, [])));
end
