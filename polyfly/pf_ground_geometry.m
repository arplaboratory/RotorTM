function ground = pf_ground_geometry(scene)
% World-space slab shared by the depth renderer and RViz scene markers.
height = 0;
if nargin>0 && isfield(scene,'ground_height'),height=scene.ground_height;end
thickness = 0.02;
ground = struct('center', [0; 0; height - thickness/2], ...
    'size', [40; 40; thickness]);
end
