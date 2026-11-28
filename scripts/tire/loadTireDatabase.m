function database = loadTireDatabase(options)
%LOADTIREDATABASE Load the fitted TTC tire profile database from TireModelData.mat.
%   DATABASE = LOADTIREDATABASE() reads the multi-round tire profile database
%   without duplicating it inside VehicleData.sldd, using a file-timestamp cache.

arguments
    options.DatabasePath (1, 1) string = ""
end

databasePath = options.DatabasePath;
if strlength(databasePath) == 0
    projectRoot = string(fileparts(fileparts(fileparts(mfilename("fullpath")))));
    databasePath = fullfile(projectRoot, "data", "TireData", "TireModelData.mat");
end
assert(isfile(databasePath), "FSAE:TireModel:DatabaseMissing", ...
    "Tire model database file was not found: %s", databasePath);

info = dir(databasePath);
persistent cachedPath cachedDatenum cachedDatabase
if ~isempty(cachedDatabase) && strcmpi(string(cachedPath), databasePath) && ...
        isequal(cachedDatenum, info.datenum)
    database = cachedDatabase;
    return
end

loaded = load(databasePath, "database");
assert(isfield(loaded, "database") && isstruct(loaded.database) && ...
    isfield(loaded.database, "Profiles") && ~isempty(loaded.database.Profiles), ...
    "FSAE:TireModel:InvalidDatabase", ...
    "Tire model database file does not contain a valid 'database.Profiles' record: %s", ...
    databasePath);
database = loaded.database;
cachedPath = databasePath;
cachedDatenum = info.datenum;
cachedDatabase = database;
end
