function u = project_lines(y, th, P)
%PROJECT_LINES Pixel column of each tape centre on the camera scan row.
% NaN for unused lines. Same pinhole model as lane_model.py.

cb = cos(P.base_pitch); sb = sin(P.base_pitch);
offset = cb*P.cam_x + sb*P.cam_z;
height = -sb*P.cam_x + cb*P.cam_z;
pitch = P.base_pitch + P.cam_pitch;
ray = (P.scan_row - P.cy)/P.fx;
ahead = cos(pitch) - ray*sin(pitch);
depth = (P.tape_z - height)/(-sin(pitch) - ray*cos(pitch));
camy = y + sin(th)*offset + cos(th)*P.cam_y;
u = nan(3,1);
for i = 1:P.n_lines
    u(i) = P.cx + P.fx*(camy + depth*ahead*sin(th) - P.lines(i))/(depth*cos(th));
end
end
