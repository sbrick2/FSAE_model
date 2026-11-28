function geometry = suspensionWheelGeometry(xyz, tireRadius_mm, dimensions)
%SUSPENSIONWHEELGEOMETRY Tire/rim envelopes aligned with the outward wheel axis.
% Positive ET places the installation reference plane outward from WheelCenter.
arguments
    xyz (10,3) double {mustBeReal,mustBeFinite}
    tireRadius_mm (1,1) double {mustBeReal,mustBeFinite,mustBePositive}
    dimensions (1,1) struct = suspensionWheelDimensions()
end
normal = xyz(10,:)-xyz(9,:);
vertical = [0 0 1];
if norm(normal)>eps
    normal = normal/norm(normal);
    vertical = vertical-normal(3)*normal;
end
if norm(normal)<=eps || norm(vertical)<=eps
    geometry = struct('Tire',nan(57,73,3),'Rim',nan(2,73,3), ...
        'MountPlane',nan(2,73,3),'RimEdges',nan(147,3), ...
        'Outline',nan(73,3),'ETLine',nan(2,3), ...
        'MountCenter_mm',nan(1,3),'ETLabelPosition_mm',nan(1,3), ...
        'Extent_mm',xyz);
    return
end
vertical = vertical/norm(vertical);
forward = cross(normal,vertical);
angle = linspace(0,2*pi,73);
radial = cos(angle')*vertical+sin(angle')*forward;
rimRadius = dimensions.RimDiameter_mm/2;
rimHalfWidth = dimensions.RimWidth_mm/2;
tireHalfWidth = dimensions.TireWidth_mm/2;
height = tireRadius_mm-rimRadius;
% Rounded nominal section, with bead opening and a broad tread. It is an
% envelope illustration rather than a manufacturer's measured tire profile.
sectionOffset = [-rimHalfWidth -tireHalfWidth -0.94*tireHalfWidth ...
    -0.75*tireHalfWidth 0.75*tireHalfWidth 0.94*tireHalfWidth ...
    tireHalfWidth rimHalfWidth];
sectionRadius = [rimRadius rimRadius+0.35*height tireRadius_mm-0.12*height ...
    tireRadius_mm tireRadius_mm tireRadius_mm-0.12*height ...
    rimRadius+0.35*height rimRadius];
parameter = linspace(1,8,57);
tire = revolve(pchip(1:8,sectionOffset,parameter), ...
    pchip(1:8,sectionRadius,parameter));
rim = revolve([-rimHalfWidth rimHalfWidth],[rimRadius rimRadius]);
mountPlane = revolve([dimensions.ET_mm dimensions.ET_mm],[0 rimRadius]);
firstEdge = xyz(9,:)-rimHalfWidth*normal+rimRadius*radial;
secondEdge = xyz(9,:)+rimHalfWidth*normal+rimRadius*radial;
mountCenter = xyz(9,:)+dimensions.ET_mm*normal;
dimensionBase = xyz(9,:)-0.65*rimRadius*vertical;
geometry = struct('Tire',tire,'Rim',rim,'MountPlane',mountPlane, ...
    'RimEdges',[firstEdge;nan(1,3);secondEdge], ...
    'Outline',xyz(9,:)+tireRadius_mm*radial, ...
    'ETLine',[dimensionBase;dimensionBase+dimensions.ET_mm*normal], ...
    'MountCenter_mm',mountCenter, ...
    'ETLabelPosition_mm',dimensionBase+0.5*dimensions.ET_mm*normal-12*vertical, ...
    'Extent_mm',[reshape(tire,[],3);reshape(rim,[],3);mountCenter]);

    function points = revolve(offset,radius)
        points = zeros(numel(offset),numel(angle),3);
        for dim = 1:3
            points(:,:,dim) = xyz(9,dim)+offset(:)*normal(dim)+radius(:)*radial(:,dim)';
        end
    end
end
