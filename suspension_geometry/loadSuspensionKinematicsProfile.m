function profile = loadSuspensionKinematicsProfile(source)
%LOADSUSPENSIONKINEMATICSPROFILE Read a saved profile or validate a struct.
arguments
    source
end
if isstruct(source)
    profile=source;
else
    filename=string(source);
    assert(isscalar(filename) && isfile(filename), ...
        'SuspensionGeometry:ProfileFile','找不到整车曲线包文件。');
    loaded=load(filename,'suspensionProfile');
    assert(isfield(loaded,'suspensionProfile'), ...
        'SuspensionGeometry:ProfileFormat','MAT 文件需要包含 suspensionProfile（四轮曲线包）。');
    profile=loaded.suspensionProfile;
    profile.ProfileFile=filename;
end
validateSuspensionKinematicsProfile(profile);
end
