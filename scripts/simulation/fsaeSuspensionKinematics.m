function [camber,steerCorrection,rangeClamped] = fsaeSuspensionKinematics( ...
        travel,roll,pitch,tableData)
%FSAESUSPENSIONKINEMATICS Compilable lookup of four-wheel bump geometry.
% Travel m and angles rad; positive wheel steering turns left. Camber output
% is tire inclination toward +Y, with opposite signs for mirrored wheel lean.
% Missing profile
% keeps the historical zero camber/zero toe behavior. No extrapolation.
%#codegen
camber=zeros(4,1); steerCorrection=zeros(4,1); rangeClamped=false(4,1);
if tableData(1,10)==0, return; end
side=[1;-1;1;-1];
for wheel=1:4
    z=travel(wheel);
    bounded=min(tableData(end,1),max(tableData(1,1),z));
    rangeClamped(wheel)=z~=bounded;
    gamma=interp1(tableData(:,1),tableData(:,1+wheel),bounded,'linear');
    delta=interp1(tableData(:,1),tableData(:,5+wheel),bounded,'linear');
    % Transform the outward wheel normal by body roll and pitch. Normals
    % use camber-positive-top-out on both sides; steering-positive-left.
    nx=-side(wheel)*cos(gamma)*sin(delta);
    ny=side(wheel)*cos(gamma)*cos(delta);
    nz=-sin(gamma);
    rolledY=cos(roll)*ny-sin(roll)*nz;
    rolledZ=sin(roll)*ny+cos(roll)*nz;
    worldX=cos(pitch)*nx+sin(pitch)*rolledZ;
    worldZ=-sin(pitch)*nx+cos(pitch)*rolledZ;
    camber(wheel)=-side(wheel)*asin(min(1,max(-1,worldZ)));
    steerCorrection(wheel)=atan2(-side(wheel)*worldX,side(wheel)*rolledY);
end
end
