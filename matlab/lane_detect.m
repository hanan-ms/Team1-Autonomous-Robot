function [valid, px] = lane_detect(row, P)
%LANE_DETECT Threshold one grey scan row and return tape centres.
% Same grouping rule as the ROS detectors: dark run of 2..40 columns,
% exactly n_lines runs (Task 1 also checks the lane width).

px = zeros(3,1);
count = 0; first = 0; last = 0;
for c = 1:P.img_w + 4
    dark = c <= P.img_w && row(min(c, P.img_w)) <= 80;
    if dark
        if first == 0
            first = c;
        end
        last = c;
    elseif first > 0 && c - last > 2
        wid = last - first + 1;
        if wid >= 2 && wid <= 40
            count = count + 1;
            if count <= 3
                px(count) = (first + last)/2 - 1;   % 0-based column
            end
        end
        first = 0;
    end
end
valid = count == P.n_lines;
if valid && P.task == 1
    span = px(2) - px(1);
    valid = span >= 0.15*P.img_w && span <= 0.65*P.img_w;
end
end
