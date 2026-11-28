function [centerline, diagnostics, metricCenterline] = extractFsg26TrackCenterline(options)
%EXTRACTFSG26TRACKCENTERLINE Trace the FSG26 dynamic-area driving line.
%   CENTERLINE is in source-image pixels. METRICCENTERLINE uses a uniform
%   image-to-metre scale chosen so that the closed lap is exactly 1000 m.
%   Four orange slalom cones are bypassed alternately. In the four widened
%   areas, green dots bound the overtaking lane and blue dots bound the
%   yield lane; the exported route follows the green lane. The scale is a simulation
%   normalization, not a measured dimension from the source map.

arguments
    options.ImagePath (1, 1) string = ""
    options.OutputFolder (1, 1) string = ""
    options.SampleDistancePixels (1, 1) double {mustBePositive} = 2
end

projectRoot = string(fileparts(fileparts(fileparts(mfilename("fullpath")))));
if options.ImagePath == ""
    options.ImagePath = fullfile(projectRoot, "data", "TrackData", ...
        "FSG26_map_v20260726_main.jpg");
end
if options.OutputFolder == ""
    options.OutputFolder = fullfile(projectRoot, "data", "TrackData");
end
assert(isfile(options.ImagePath), "FSAE:FSG26:MissingImage", ...
    "FSG26 source image is missing: %s", options.ImagePath);
image = imread(options.ImagePath);
assert(isequal(size(image), [2115, 2991, 3]), ...
    "FSAE:FSG26:ImageSize", ...
    "This extraction profile requires the 2115-by-2991 FSG26 map.");

% Limit segmentation to the grey dynamic-area roadway. Saturated blue
% passing-zone marks and orange cones do not enter this neutral-grey mask.
rowRange = 260:1650;
columnRange = 1:820;
crop = image(rowRange, columnRange, :);
rgb = double(crop);
intensity = mean(rgb, 3);
chroma = max(rgb, [], 3) - min(rgb, [], 3);
roadMask = intensity >= 125 & intensity <= 225 & chroma < 18;
roadMask = imopen(roadMask, strel("disk", 3, 0));
roadMask = imclose(roadMask, strel("disk", 4, 0));
roadMask = bwareaopen(roadMask, 200);
roadMask = bwareafilt(roadMask, 1);

skeleton = bwskel(roadMask, MinBranchLength = 40);
skeleton = bwmorph(skeleton, "spur", Inf);
[pathRows, pathColumns, coverage] = traceClosedSkeleton( ...
    skeleton, [433, 1303 - rowRange(1) + 1]);
pathPixels = [double(pathColumns), double(pathRows + rowRange(1) - 1)];
pixelSteps = diff([pathPixels; pathPixels(1, :)]);
step = hypot(pixelSteps(:, 1), pixelSteps(:, 2));
arc = [0; cumsum(step)];
assert(all(diff(arc) > 0), "FSAE:FSG26:RepeatedSkeletonPixel", ...
    "The traced centerline contains a repeated adjacent pixel.");
pixelLength = arc(end);
sampleCount = max(3, round(pixelLength / options.SampleDistancePixels));
sampleDistance = pixelLength / sampleCount;
sampleArc = (0:sampleCount - 1)' * sampleDistance;
closedPixels = [pathPixels; pathPixels(1, :)];
x = interp1(arc, closedPixels(:, 1), sampleArc, "pchip");
y = interp1(arc, closedPixels(:, 2), sampleArc, "pchip");
x = smoothCircular(x, 5 / sampleDistance);
y = smoothCircular(y, 5 / sampleDistance);

cones = detectSlalomCones(image);
tangent = cones{end, :} - cones{1, :};
tangent = tangent / norm(tangent);
normal = [-tangent(2), tangent(1)];
side = [1; -1; 1; -1];
coneOffset = 14;  % px, alternating left/right of the four cones
for index = 1:height(cones)
    distance = hypot(x - cones.x_px(index), y - cones.y_px(index));
    [~, nearest] = min(distance);
    target = [cones.x_px(index), cones.y_px(index)] + ...
        side(index) * coneOffset * normal;
    delta = target - [x(nearest), y(nearest)];
    arcDistance = abs(sampleArc - sampleArc(nearest));
    arcDistance = min(arcDistance, pixelLength - arcDistance);
    weight = exp(-0.5 * (arcDistance / 18).^2);
    x = x + delta(1) * weight;
    y = y + delta(2) * weight;
end

[x, y, passingZones, yieldCenterlines] = tracePassingLanes( ...
    x, y, crop, roadMask, rowRange(1), sampleDistance);
[x, y, straightSmoothing] = smoothStraightSections( ...
    x, y, sampleDistance, cones, passingZones);
straightX = x;
straightY = y;
x = smoothCircular(x, 10 / sampleDistance);
y = smoothCircular(y, 10 / sampleDistance);
globalSmoothingMaximumCorrection = max(hypot( ...
    x - straightX, y - straightY));

% Lane diagnostics must describe the exported path after straightening.
hsvImage = rgb2hsv(crop);
greenMarks = hsvImage(:, :, 1) >= 0.20 & ...
    hsvImage(:, :, 1) <= 0.48 & ...
    hsvImage(:, :, 2) >= 0.28 & hsvImage(:, :, 3) >= 0.25;
greenDistance = bwdist(greenMarks);
station = (0:sampleCount - 1)' * sampleDistance;
for zoneIndex = 1:height(passingZones)
    core = station >= passingZones.CoreStartStationPixels(zoneIndex) & ...
        station <= passingZones.CoreEndStationPixels(zoneIndex);
    [clearance, nearest] = min(sampleDistanceField( ...
        greenDistance, x(core), y(core), rowRange(1)));
    coreIndices = find(core);
    passingZones.MinimumGreenClearancePixels(zoneIndex) = clearance;
    passingZones.NearestGreenX(zoneIndex) = x(coreIndices(nearest));
    passingZones.NearestGreenY(zoneIndex) = y(coreIndices(nearest));
end
assert(all(passingZones.MinimumGreenClearancePixels >= 5), ...
    "FSAE:FSG26:StraightSmoothingGreenClearance", ...
    "Straight smoothing moved the route too close to green lane markings.");

% The approved start lies on the course alongside red map marker 7, not
% at the black dashed line near the lower part of the image. Keep the
% traced driving order and rotate the closed samples to that location.
startTarget = [642, 418];
distanceToStart = hypot(x - startTarget(1), y - startTarget(2));
[~, startIndex] = min(distanceToStart);
assert(distanceToStart(startIndex) < 5, "FSAE:FSG26:MissingStart", ...
    "No centreline sample was found beside red map marker 7.");
x = circshift(x, 1 - startIndex);
y = circshift(y, 1 - startIndex);
closedX = [x; x(1)];
closedY = [y; y(1)];
s = [0; cumsum(hypot(diff(closedX), diff(closedY)))];
centerline = table(s(1:end - 1), x, y, ...
    VariableNames = ["s_px", "x_px", "y_px"]);
scaleMetersPerPixel = 1000 / s(end);
metricCenterline = table( ...
    centerline.s_px * scaleMetersPerPixel, ...
    (x - x(1)) * scaleMetersPerPixel, ...
    -(y - y(1)) * scaleMetersPerPixel, ...
    VariableNames = ["s_m", "x_m", "y_m"]);

% Quality checks: keep every slalom cone outside a 9 px centreline
% clearance and keep the route off the blue overtaking-zone markings.
coneClearance = zeros(height(cones), 1);
for index = 1:height(cones)
    coneClearance(index) = min(hypot( ...
        x - cones.x_px(index), y - cones.y_px(index)));
end
assert(all(coneClearance >= 9), "FSAE:FSG26:SlalomClearance", ...
    "The slalom line crosses an orange cone.");
hsvImage = rgb2hsv(crop);
passingMarks = hsvImage(:, :, 1) >= 0.52 & ...
    hsvImage(:, :, 1) <= 0.70 & ...
    hsvImage(:, :, 2) >= 0.35 & hsvImage(:, :, 3) >= 0.3;
passingDistance = bwdist(passingMarks);
sampleColumns = min(max(round(x), 1), size(crop, 2));
sampleRows = min(max(round(y) - rowRange(1) + 1, 1), size(crop, 1));
passingClearance = passingDistance( ...
    sub2ind(size(passingDistance), sampleRows, sampleColumns));
[minimumPassingClearance, nearestPassingIndex] = min(passingClearance);
assert(minimumPassingClearance >= 5, ...
    "FSAE:FSG26:PassingZone", ...
    "The centreline reaches %.1f px from blue markings at (%.1f, %.1f).", ...
    minimumPassingClearance, x(nearestPassingIndex), y(nearestPassingIndex));
roadEnvelope = imdilate(roadMask, strel("disk", 3, 0));
assert(all(roadEnvelope(sub2ind(size(roadEnvelope), ...
    sampleRows, sampleColumns))), "FSAE:FSG26:OutsideRoad", ...
    "The centreline leaves the grey-road envelope.");

diagnostics = struct( ...
    "SourceImage", options.ImagePath, ...
    "SourceImageSHA256", fileSHA256(options.ImagePath), ...
    "CoordinateSystem", "source-image pixels; x right, y down", ...
    "StartMarker", "course beside red square 7", ...
    "StartPixel", [x(1), y(1)], ...
    "IsClosed", true, ...
    "SampleCount", sampleCount, ...
    "LengthPixels", s(end), ...
    "LengthMeters", 1000, ...
    "ScaleMetersPerPixel", scaleMetersPerPixel, ...
    "SkeletonCoverage", coverage, ...
    "SlalomCones", cones, ...
    "SlalomConeClearancePixels", coneClearance, ...
    "PassingZones", passingZones, ...
    "StraightSmoothing", straightSmoothing, ...
    "GlobalSmoothingSigmaPixels", 10, ...
    "GlobalSmoothingMaximumCorrectionPixels", ...
    globalSmoothingMaximumCorrection, ...
    "YieldCenterlines", yieldCenterlines, ...
    "MinimumBlueMarkClearancePixels", minimumPassingClearance, ...
    "ScaleNote", "1000 m normalization is assumed, not measured from this map");

if ~isfolder(options.OutputFolder)
    mkdir(options.OutputFolder);
end
csvFile = fullfile(options.OutputFolder, "FSG26_centerline_pixels.csv");
metricCsvFile = fullfile(options.OutputFolder, "FSG26_centerline_1000m.csv");
previewFile = fullfile(options.OutputFolder, "FSG26_centerline_preview.png");
lanesFile = fullfile(options.OutputFolder, ...
    "FSG26_yield_lane_reference_pixels.csv");
writetable(centerline, csvFile);
writetable(metricCenterline, metricCsvFile);
writetable(yieldCenterlines, lanesFile);
writePreview(crop, x, y, cones, yieldCenterlines, rowRange(1), previewFile);
diagnostics.CsvFile = csvFile;
diagnostics.MetricCsvFile = metricCsvFile;
diagnostics.YieldCenterlineCsvFile = lanesFile;
diagnostics.PreviewFile = previewFile;
end

function [x, y, segments] = smoothStraightSections( ...
    x, y, sampleDistance, cones, passingZones)
% Project long, nearly straight runs onto their best-fit line. The
% fifth-order shoulder leaves the neighbouring bends and lane splits C2
% continuous, while the slalom and overtaking entrances stay untouched.
lookAhead = max(2, round(25 / sampleDistance));
forwardX = circshift(x, -lookAhead) - x;
forwardY = circshift(y, -lookAhead) - y;
backwardX = x - circshift(x, lookAhead);
backwardY = y - circshift(y, lookAhead);
turnAngle = abs(atan2(backwardX .* forwardY - ...
    backwardY .* forwardX, backwardX .* forwardX + ...
    backwardY .* forwardY));
eligible = turnAngle < 0.10;
for coneIndex = 1:height(cones)
    eligible(hypot(x - cones.x_px(coneIndex), ...
        y - cones.y_px(coneIndex)) < 45) = false;
end
station = (0:numel(x) - 1)' * sampleDistance;
for zoneIndex = 1:height(passingZones)
    entry = passingZones.CoreStartStationPixels(zoneIndex);
    exit = passingZones.CoreEndStationPixels(zoneIndex);
    eligible(abs(station - entry) < 50 | ...
        abs(station - exit) < 50) = false;
end

edges = diff([false; eligible; false]);
starts = find(edges == 1);
ends = find(edges == -1) - 1;
segmentStart = zeros(0, 1);
segmentEnd = zeros(0, 1);
sampleCounts = zeros(0, 1);
rmsBefore = zeros(0, 1);
rmsAfter = zeros(0, 1);
maximumCorrection = zeros(0, 1);
for runIndex = 1:numel(starts)
    indices = starts(runIndex):ends(runIndex);
    if numel(indices) * sampleDistance < 80
        continue
    end
    points = [x(indices), y(indices)];
    midpoint = mean(points, 1);
    [~, ~, directions] = svd(points - midpoint, 0);
    normal = directions(:, 2);
    crossTrack = (points - midpoint) * normal;
    shoulder = min(25, numel(indices) * sampleDistance / 4);
    distanceFromEnd = min((0:numel(indices) - 1)', ...
        (numel(indices) - 1:-1:0)') * sampleDistance;
    weight = smootherstep(min(distanceFromEnd / shoulder, 1));
    correction = -crossTrack .* weight;
    x(indices) = x(indices) + correction * normal(1);
    y(indices) = y(indices) + correction * normal(2);
    segmentStart(end + 1, 1) = station(indices(1)); %#ok<AGROW>
    segmentEnd(end + 1, 1) = station(indices(end)); %#ok<AGROW>
    sampleCounts(end + 1, 1) = numel(indices); %#ok<AGROW>
    rmsBefore(end + 1, 1) = sqrt(mean(crossTrack.^2)); %#ok<AGROW>
    rmsAfter(end + 1, 1) = ...
        sqrt(mean((crossTrack + correction).^2)); %#ok<AGROW>
    maximumCorrection(end + 1, 1) = max(abs(correction)); %#ok<AGROW>
end
segments = table(segmentStart, segmentEnd, sampleCounts, ...
    rmsBefore, rmsAfter, maximumCorrection, VariableNames = ...
    ["StartStationPixels", "EndStationPixels", "SampleCount", ...
    "RmsCrossTrackBeforePixels", "RmsCrossTrackAfterPixels", ...
    "MaximumCorrectionPixels"]);
end

function [x, y, zones, yieldLines] = tracePassingLanes( ...
    x, y, crop, roadMask, firstRow, sampleDistance)
% The full grey-road skeleton is unreliable at a lane split. Use the two
% green-dot boundaries to derive the overtaking centre, and the two blue
% rows only to identify the separate yield branch and its extent.
hsvImage = rgb2hsv(crop);
blueMarks = hsvImage(:, :, 1) >= 0.52 & ...
    hsvImage(:, :, 1) <= 0.70 & ...
    hsvImage(:, :, 2) >= 0.35 & hsvImage(:, :, 3) >= 0.3;
greenMarks = hsvImage(:, :, 1) >= 0.20 & ...
    hsvImage(:, :, 1) <= 0.48 & ...
    hsvImage(:, :, 2) >= 0.28 & hsvImage(:, :, 3) >= 0.25;
blueDots = markingCentroids(blueMarks, roadMask, firstRow);
greenDots = markingCentroids(greenMarks, roadMask, firstRow);
blueDistance = bwdist(blueMarks);
greenDistance = bwdist(greenMarks);
names = ["Sling Shot", "Kink", "Wings", "Pendulum"]';
boxes = [170, 700, 270, 380; ...
         680, 800, 570, 930; ...
         280, 490, 760, 1070; ...
         70, 360, 990, 1350];
minimumClearance = zeros(4, 1);
minimumGreenClearance = zeros(4, 1);
nearestGreenX = zeros(4, 1);
nearestGreenY = zeros(4, 1);
coreStarts = zeros(4, 1);
coreEnds = zeros(4, 1);
overtakingSamples = zeros(4, 1);
yieldSamples = zeros(4, 1);
greenBoundarySeparation = zeros(4, 1);
yieldLines = table(strings(0, 1), zeros(0, 1), zeros(0, 1), ...
    zeros(0, 1), VariableNames = ...
    ["Zone", "s_px", "x_px", "y_px"]);
baseX = x;
baseY = y;
station = (0:numel(x) - 1)' * sampleDistance;
tangentX = smoothCircular(baseX, 15 / sampleDistance);
tangentY = smoothCircular(baseY, 15 / sampleDistance);
dx = circshift(tangentX, -1) - circshift(tangentX, 1);
dy = circshift(tangentY, -1) - circshift(tangentY, 1);
tangentLength = hypot(dx, dy);
normalX = -dy ./ tangentLength;
normalY = dx ./ tangentLength;
for zoneIndex = 1:4
    box = boxes(zoneIndex, :);
    blueInBox = inBox(blueDots, box);
    greenInBox = inBox(greenDots, box);
    candidate = find(baseX >= box(1) - 30 & baseX <= box(2) + 30 & ...
        baseY >= box(3) - 30 & baseY <= box(4) + 30);
    B = projectMarks(blueDots(blueInBox, :), candidate, baseX, baseY, ...
        normalX, normalY, station);
    B = B(B.DistancePixels < 45 & abs(B.OffsetPixels) < 45, :);
    assert(height(B) >= 20, "FSAE:FSG26:MissingYieldLane", ...
        "The %s blue yield lane was not identified.", names(zoneIndex));
    blueStart = min(B.StationPixels);
    blueEnd = max(B.StationPixels);
    G = projectMarks(greenDots(greenInBox, :), candidate, baseX, ...
        baseY, normalX, normalY, station);
    G = G(G.DistancePixels < 30 & abs(G.OffsetPixels) < 30 & ...
        G.StationPixels >= blueStart - 45 & ...
        G.StationPixels <= blueEnd + 45, :);
    [greenNear, greenFar] = splitBoundaries(G, names(zoneIndex), "green");
    [blueNear, blueFar] = splitBoundaries(B, names(zoneIndex), "blue");
    coreStart = max([min(greenNear.StationPixels), ...
        min(greenFar.StationPixels), blueStart]);
    coreEnd = min([max(greenNear.StationPixels), ...
        max(greenFar.StationPixels), blueEnd]);
    assert(coreEnd - coreStart >= 80, ...
        "FSAE:FSG26:ShortOvertakingLane", ...
        "The %s green boundaries do not overlap enough.", names(zoneIndex));
    coreStarts(zoneIndex) = coreStart;
    coreEnds(zoneIndex) = coreEnd;
    core = station >= coreStart & station <= coreEnd;
    assert(nnz(core) >= 6, "FSAE:FSG26:CoarseSampling", ...
        "The sample spacing is too coarse for the %s lane.", ...
        names(zoneIndex));
    nearOffset = boundaryOffsets(greenNear, station(core));
    farOffset = boundaryOffsets(greenFar, station(core));
    targetOffset = smoothdata((nearOffset + farOffset) / 2, ...
        "gaussian", max(3, 2 * floor(15 / sampleDistance) + 1));
    greenBoundarySeparation(zoneIndex) = ...
        median(abs(farOffset - nearOffset));

    % The painted boundaries taper into the ordinary two-cone course.
    % Replace only the interval where both green boundaries are observed;
    % join to the unchanged outside centreline over short C2 shoulders.
    transition = 30;
    influence = station >= coreStart - transition & ...
        station <= coreEnd + transition;
    localStation = station(influence);
    firstCoreStation = station(find(core, 1, "first"));
    lastCoreStation = station(find(core, 1, "last"));
    offset = interp1(station(core), targetOffset, ...
        min(max(localStation, firstCoreStation), lastCoreStation), "pchip");
    weight = ones(size(localStation));
    entering = localStation < coreStart;
    leaving = localStation > coreEnd;
    firstSlope = (targetOffset(4) - targetOffset(1)) / ...
        (station(find(core, 1, "first") + 3) - firstCoreStation);
    lastSlope = (targetOffset(end) - targetOffset(end - 3)) / ...
        (lastCoreStation - station(find(core, 1, "last") - 3));
    offset(entering) = targetOffset(1) + ...
        firstSlope * (localStation(entering) - firstCoreStation);
    offset(leaving) = targetOffset(end) + ...
        lastSlope * (localStation(leaving) - lastCoreStation);
    weight(entering) = smootherstep((localStation(entering) - ...
        (coreStart - transition)) / transition);
    weight(leaving) = smootherstep(((coreEnd + transition) - ...
        localStation(leaving)) / transition);
    x(influence) = baseX(influence) + ...
        offset .* weight .* normalX(influence);
    y(influence) = baseY(influence) + ...
        offset .* weight .* normalY(influence);
    % Dot spacing and a tapering lane split can make a fitted boundary
    % curve miss the actual midpoint by several pixels. Within the green
    % lane, maximize clearance from green cones while staying in the grey
    % road and away from the blue yield branch; smooth the small correction
    % along the course so individual dots cannot produce a zigzag.
    refined = refineGreenCentreline(x(core), y(core), ...
        normalX(core), normalY(core), greenDistance, blueDistance, ...
        roadMask, firstRow, sampleDistance);
    correction = interp1(station(core), refined, ...
        min(max(localStation, firstCoreStation), lastCoreStation), "pchip");
    firstCorrectionSlope = (refined(4) - refined(1)) / ...
        (station(find(core, 1, "first") + 3) - firstCoreStation);
    lastCorrectionSlope = (refined(end) - refined(end - 3)) / ...
        (lastCoreStation - station(find(core, 1, "last") - 3));
    correction(entering) = refined(1) + firstCorrectionSlope * ...
        (localStation(entering) - firstCoreStation);
    correction(leaving) = refined(end) + lastCorrectionSlope * ...
        (localStation(leaving) - lastCoreStation);
    x(influence) = x(influence) + ...
        correction .* weight .* normalX(influence);
    y(influence) = y(influence) + ...
        correction .* weight .* normalY(influence);
    overtakingSamples(zoneIndex) = nnz(influence);
    minimumClearance(zoneIndex) = min(sampleDistanceField( ...
        blueDistance, x(core), y(core), firstRow));
    [minimumGreenClearance(zoneIndex), nearestGreen] = min( ...
        sampleDistanceField(greenDistance, x(core), y(core), firstRow));
    coreIndices = find(core);
    nearestGreenX(zoneIndex) = x(coreIndices(nearestGreen));
    nearestGreenY(zoneIndex) = y(coreIndices(nearestGreen));

    yieldStart = max(min(blueNear.StationPixels), ...
        min(blueFar.StationPixels));
    yieldEnd = min(max(blueNear.StationPixels), ...
        max(blueFar.StationPixels));
    yieldIndex = station >= yieldStart & station <= yieldEnd;
    yieldOffset = (boundaryOffsets(blueNear, station(yieldIndex)) + ...
        boundaryOffsets(blueFar, station(yieldIndex))) / 2;
    yieldSamples(zoneIndex) = nnz(yieldIndex);
    yieldLines = [yieldLines; table( ...
        repmat(names(zoneIndex), yieldSamples(zoneIndex), 1), ...
        station(yieldIndex), ...
        baseX(yieldIndex) + yieldOffset .* normalX(yieldIndex), ...
        baseY(yieldIndex) + yieldOffset .* normalY(yieldIndex), ...
        VariableNames = ["Zone", "s_px", "x_px", "y_px"])]; %#ok<AGROW>
end

zones = table(names, coreStarts, coreEnds, overtakingSamples, ...
    yieldSamples, greenBoundarySeparation, minimumClearance, ...
    minimumGreenClearance, nearestGreenX, nearestGreenY, ...
    VariableNames = ["Name", "CoreStartStationPixels", ...
    "CoreEndStationPixels", "OvertakingSamples", "YieldSamples", ...
    "MedianGreenLaneWidthPixels", "MinimumBlueClearancePixels", ...
    "MinimumGreenClearancePixels", "NearestGreenX", "NearestGreenY"]);
end

function correction = refineGreenCentreline(x, y, nx, ny, ...
    greenDistance, blueDistance, roadMask, firstRow, sampleDistance)
shifts = -10:10;
scores = -Inf(numel(x), numel(shifts));
roadEnvelope = imdilate(roadMask, strel("disk", 2, 0));
for index = 1:numel(shifts)
    shiftedX = x + shifts(index) * nx;
    shiftedY = y + shifts(index) * ny;
    greenClearance = sampleDistanceField( ...
        greenDistance, shiftedX, shiftedY, firstRow);
    blueClearance = sampleDistanceField( ...
        blueDistance, shiftedX, shiftedY, firstRow);
    insideRoad = sampleDistanceField( ...
        roadEnvelope, shiftedX, shiftedY, firstRow);
    scores(:, index) = min(greenClearance, 9) - ...
        0.02 * shifts(index)^2;
    scores(blueClearance < 6 | insideRoad == 0, index) = -Inf;
end
[bestScore, bestIndex] = max(scores, [], 2);
assert(all(isfinite(bestScore)), "FSAE:FSG26:NoGreenLane", ...
    "No valid green overtaking-lane centre was found.");
correction = shifts(bestIndex)';
correction = smoothdata(correction, "gaussian", ...
    max(3, 2 * floor(18 / sampleDistance) + 1));
end

function points = markingCentroids(mask, roadMask, firstRow)
components = bwconncomp(mask);
properties = regionprops(components, "Area", "Centroid");
keep = [properties.Area] >= 2 & [properties.Area] <= 35;
positions = vertcat(properties(keep).Centroid);
distanceToRoad = bwdist(roadMask);
columns = min(max(round(positions(:, 1)), 1), size(mask, 2));
rows = min(max(round(positions(:, 2)), 1), size(mask, 1));
positions = positions(distanceToRoad(sub2ind(size(mask), rows, ...
    columns)) <= 6, :);
points = [positions(:, 1), positions(:, 2) + firstRow - 1];
end

function keep = inBox(points, box)
keep = points(:, 1) >= box(1) & points(:, 1) <= box(2) & ...
    points(:, 2) >= box(3) & points(:, 2) <= box(4);
end

function marks = projectMarks(points, candidate, x, y, nx, ny, station)
count = size(points, 1);
markStation = zeros(count, 1);
offset = zeros(count, 1);
distance = zeros(count, 1);
for index = 1:count
    [distance(index), nearest] = min(hypot( ...
        x(candidate) - points(index, 1), ...
        y(candidate) - points(index, 2)));
    nearest = candidate(nearest);
    markStation(index) = station(nearest);
    offset(index) = (points(index, 1) - x(nearest)) * nx(nearest) + ...
        (points(index, 2) - y(nearest)) * ny(nearest);
end
marks = table(markStation, offset, distance, ...
    VariableNames = ["StationPixels", "OffsetPixels", "DistancePixels"]);
end

function [near, far] = splitBoundaries(marks, name, color)
assert(height(marks) >= 16, "FSAE:FSG26:MissingLaneMarks", ...
    "%s has too few %s lane markings.", name, color);
offsets = marks.OffsetPixels;
centres = [quantile(offsets, 0.25), quantile(offsets, 0.75)];
for iteration = 1:20
    low = abs(offsets - centres(1)) <= abs(offsets - centres(2));
    assert(nnz(low) >= 5 && nnz(~low) >= 5, ...
        "FSAE:FSG26:MissingLaneBoundary", ...
        "%s needs two %s lane boundaries.", name, color);
    updated = [median(offsets(low)), median(offsets(~low))];
    if max(abs(updated - centres)) < 1e-6
        break
    end
    centres = updated;
end
assert(centres(2) - centres(1) >= 7, ...
    "FSAE:FSG26:CollapsedLane", ...
    "%s %s boundaries collapsed into one line.", name, color);
near = sortrows(marks(low, :), "StationPixels");
far = sortrows(marks(~low, :), "StationPixels");
end

function offsets = boundaryOffsets(marks, queryStation)
[uniqueStation, ~, group] = unique(marks.StationPixels);
uniqueOffset = accumarray(group, marks.OffsetPixels, [], @median);
offsets = interp1(uniqueStation, uniqueOffset, queryStation, "pchip");
end

function values = smootherstep(t)
values = t.^3 .* (t .* (6 * t - 15) + 10);
end

function distance = sampleDistanceField(field, x, y, firstRow)
columns = min(max(round(x), 1), size(field, 2));
rows = min(max(round(y) - firstRow + 1, 1), size(field, 1));
distance = field(sub2ind(size(field), rows, columns));
end

function [pathRows, pathColumns, coverage] = traceClosedSkeleton(skeleton, target)
[allRows, allColumns] = find(skeleton);
assert(~isempty(allRows), "FSAE:FSG26:EmptySkeleton", ...
    "No grey driving course remained after segmentation.");
[~, startIndex] = min(hypot(allColumns - target(1), ...
    allRows - target(2)));
start = [allRows(startIndex), allColumns(startIndex)];
startNeighbors = neighbors(skeleton, start);
assert(size(startNeighbors, 1) >= 2, "FSAE:FSG26:StartDisconnected", ...
    "The centerline is not connected at the timing line.");

bestPath = zeros(0, 2);
for direction = 1:size(startNeighbors, 1)
    path = zeros(nnz(skeleton) + 2, 2);
    path(1, :) = start;
    count = 1;
    previous = start;
    current = startNeighbors(direction, :);
    visited = false(size(skeleton));
    visited(start(1), start(2)) = true;
    completedLoop = false;
    while count < size(path, 1)
        count = count + 1;
        path(count, :) = current;
        visited(current(1), current(2)) = true;
        next = neighbors(skeleton, current);
        next = next(~all(next == previous, 2), :);
        if count > 100 && any(all(next == start, 2))
            completedLoop = true;
            break
        end
        keep = ~visited(sub2ind(size(visited), next(:, 1), next(:, 2)));
        next = next(keep, :);
        if isempty(next)
            count = 0;
            break
        end
        incoming = current - previous;
        [~, chosen] = max((next - current) * incoming');
        previous = current;
        current = next(chosen, :);
    end
    if completedLoop && count > size(bestPath, 1)
        bestPath = path(1:count, :);
    end
end
assert(~isempty(bestPath), "FSAE:FSG26:OpenTrace", ...
    "The traced centerline did not close at the start point.");
coverage = size(bestPath, 1) / nnz(skeleton);
assert(coverage >= 0.95, "FSAE:FSG26:IncompleteLoop", ...
    "Traced only %.1f%% of the course skeleton.", 100 * coverage);
pathRows = bestPath(:, 1);
pathColumns = bestPath(:, 2);
end

function points = neighbors(mask, point)
[offsetRows, offsetColumns] = ndgrid(-1:1, -1:1);
candidates = [point(1) + offsetRows(:), point(2) + offsetColumns(:)];
candidates(all(candidates == point, 2), :) = [];
inBounds = candidates(:, 1) >= 1 & candidates(:, 1) <= size(mask, 1) & ...
    candidates(:, 2) >= 1 & candidates(:, 2) <= size(mask, 2);
candidates = candidates(inBounds, :);
onMask = mask(sub2ind(size(mask), candidates(:, 1), candidates(:, 2)));
points = candidates(onMask, :);
end

function output = smoothCircular(values, sigmaSamples)
radius = max(2, ceil(3 * sigmaSamples));
offset = (-radius:radius)';
kernel = exp(-0.5 * (offset / sigmaSamples).^2);
kernel = kernel / sum(kernel);
wrapped = values(mod((-radius:numel(values) + radius - 1)', ...
    numel(values)) + 1);
filtered = conv(wrapped, kernel, "same");
output = filtered(radius + (1:numel(values)));
end

function cones = detectSlalomCones(image)
hsvImage = rgb2hsv(image);
coneRegion = false(size(hsvImage, 1), size(hsvImage, 2));
coneRegion(600:940, 470:660) = true;
orange = coneRegion & hsvImage(:, :, 1) > 0.04 & ...
    hsvImage(:, :, 1) < 0.15 & hsvImage(:, :, 2) > 0.35 & ...
    hsvImage(:, :, 3) > 0.4;
components = bwconncomp(orange);
properties = regionprops(components, "Area", "Centroid");
keep = [properties.Area] >= 5 & [properties.Area] <= 40;
positions = vertcat(properties(keep).Centroid);
assert(size(positions, 1) == 4, "FSAE:FSG26:SlalomCones", ...
    "Expected four orange slalom cones; found %d.", size(positions, 1));
positions = sortrows(positions, 2);
cones = array2table(positions, VariableNames = ["x_px", "y_px"]);
end

function writePreview(crop, x, y, cones, yieldLines, firstRow, outputFile)
lineMask = false(size(crop, 1), size(crop, 2));
for index = 1:numel(x)
    next = mod(index, numel(x)) + 1;
    edgeLength = hypot(x(next) - x(index), y(next) - y(index));
    fraction = linspace(0, 1, max(2, ceil(2 * edgeLength) + 1));
    columns = min(max(round(x(index) + ...
        (x(next) - x(index)) * fraction), 1), size(crop, 2));
    rows = min(max(round(y(index) + ...
        (y(next) - y(index)) * fraction) - firstRow + 1, 1), ...
        size(crop, 1));
    lineMask(sub2ind(size(lineMask), rows, columns)) = true;
end
yieldMask = false(size(crop, 1), size(crop, 2));
yieldRows = min(max(round(yieldLines.y_px) - firstRow + 1, 1), ...
    size(crop, 1));
yieldColumns = min(max(round(yieldLines.x_px), 1), size(crop, 2));
yieldMask(sub2ind(size(yieldMask), yieldRows, yieldColumns)) = true;
yieldMask = imdilate(yieldMask, strel("disk", 1, 0));
preview = crop;
red = preview(:, :, 1);
green = preview(:, :, 2);
blue = preview(:, :, 3);
red(yieldMask) = 255;
green(yieldMask) = 170;
blue(yieldMask) = 0;
red(lineMask) = 0;
green(lineMask) = 0;
blue(lineMask) = 0;
startX = round(x(1));
startY = round(y(1)) - firstRow + 1;
[startGridX, startGridY] = meshgrid( ...
    max(1, startX - 9):min(size(crop, 2), startX + 9), ...
    max(1, startY - 9):min(size(crop, 1), startY + 9));
startRing = abs(hypot(startGridX - startX, startGridY - startY) - 7) <= 1;
startPixels = sub2ind(size(red), ...
    startGridY(startRing), startGridX(startRing));
red(startPixels) = 0;
green(startPixels) = 255;
blue(startPixels) = 255;
for index = 1:height(cones)
    cx = round(cones.x_px(index));
    cy = round(cones.y_px(index)) - firstRow + 1;
    [localX, localY] = meshgrid(max(1, cx - 10):min(size(crop, 2), cx + 10), ...
        max(1, cy - 10):min(size(crop, 1), cy + 10));
    circle = abs(hypot(localX - cx, localY - cy) - 8) <= 1;
    indices = sub2ind(size(red), localY(circle), localX(circle));
    red(indices) = 255;
    green(indices) = 255;
    blue(indices) = 0;
end
preview(:, :, 1) = red;
preview(:, :, 2) = green;
preview(:, :, 3) = blue;
imwrite(preview, outputFile);
end

function digest = fileSHA256(filePath)
fileID = fopen(filePath, "rb");
assert(fileID >= 0, "FSAE:FSG26:UnreadableImage", ...
    "Unable to read source image: %s", filePath);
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
end
