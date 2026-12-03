function ground = pf_ground_geometry
% World-space slab shared by the depth renderer and RViz scene markers.
height = 0;
thickness = 0.02;
ground = struct('center', [0; 0; height - thickness/2], ...
    'size', [40; 40; thickness]);
end
