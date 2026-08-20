function over = joint_angle_limit_detect(q, qmax, qmin, over_last)

mos_in  = 2*pi/180;
mos_out = 4*pi/180;

upper_in  = qmax - mos_in;
upper_out = qmax - mos_out;
lower_in  = qmin + mos_in;
lower_out = qmin + mos_out;

over = over_last;

if ~over_last
    if q > upper_in || q < lower_in
        over = true;
    end
else
    if q < upper_out && q > lower_out
        over = false;
    end
end
