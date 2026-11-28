function [data, bus] = makePathTrackingTrackDataInterface(track)
%MAKEPATHTRACKINGTRACKDATAINTERFACE Size a simulation's static track bus.
%   Power-of-two capacities limit the number of compilation variants while
%   avoiding copies of unused 262144-element arrays at every solver step.
%   The dictionary's default bus and standalone packing API are unchanged.

arguments
    track (1, 1) struct
end

maximumCapacity = 262144;
sampleCount = numel(track.X);
assert(sampleCount <= maximumCapacity, "FSAE:PathTrackingTrackTooLong", ...
    "Track has %d samples but the PathTracking track bus supports %d.", ...
    sampleCount, maximumCapacity);
capacity = max(1024, 2 ^ nextpow2(max(1, sampleCount)));
data = makePathTrackingTrackData(track, capacity);
bus = makePathTrackingTrackDataBus(capacity);
end
