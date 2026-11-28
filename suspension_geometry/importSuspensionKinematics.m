function receipt = importSuspensionKinematics(source, options)
%IMPORTSUSPENSIONKINEMATICS Persist a validated profile in Vehicle parameters.
arguments
    source
    options.DictionaryPath (1,1) string = defaultDictionaryPath()
    options.CreateBackup (1,1) logical = true
end
profile=loadSuspensionKinematicsProfile(source);
projectRoot=string(fileparts(fileparts(mfilename('fullpath'))));
profile.Source=normalizeSourcePath(profile.Source,projectRoot);
dictionary=Simulink.data.dictionary.open(options.DictionaryPath);
cleanup=onCleanup(@()close(dictionary));
assert(~dictionary.HasUnsavedChanges,'SuspensionGeometry:UnsavedDictionary', ...
    '车辆字典有未保存修改，请先保存或撤销这些修改，再导入曲线。');
section=getSection(dictionary,'Design Data'); entry=getEntry(section,'Vehicle');
vehicle=getValue(entry);
backup="";
if options.CreateBackup
    backupFolder=fullfile(projectRoot,'cache','suspension_geometry','backups');
    if ~isfolder(backupFolder), mkdir(backupFolder); end
    backup=fullfile(backupFolder,"VehicleData_"+string(datetime('now',Format='yyyyMMdd_HHmmss_SSS'))+".sldd");
    copyfile(options.DictionaryPath,backup);
end
vehicle.SuspensionKinematics=profile;
try
    setValue(entry,vehicle); saveChanges(dictionary);
catch exception
    discardChanges(dictionary); rethrow(exception)
end
receipt=struct('DictionaryPath',options.DictionaryPath,'BackupPath',backup, ...
    'Source',profile.Source,'ValidTravel_m',profile.RuntimeTable([1 end],1)', ...
    'SampleCount',size(profile.RuntimeTable,1),'Profile',profile);
end

function filename = defaultDictionaryPath()
root=string(fileparts(fileparts(mfilename('fullpath'))));
filename=fullfile(root,'data','VehicleData.sldd');
end

function normalized = normalizeSourcePath(sourcePath, projectRoot)
normalized = string(sourcePath);
if strlength(normalized) == 0
    return
end
rootClean = regexprep(char(projectRoot), '[\\/]+$', '');
prefix = [rootClean, filesep];
if startsWith(normalized, string(prefix), IgnoreCase = true)
    rel = extractAfter(normalized, strlength(prefix));
    normalized = replace(rel, "\", "/");
end
end
