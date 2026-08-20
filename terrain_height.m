function z = terrain_height(x,y)

z = 0;
 
if x <= 1.2
    z = 0;
elseif x > 1.2 && x <= 1.4
    z = 0.08;
elseif x > 1.4 && x <= 1.6
    z = 0.16;
elseif x > 1.6 && x <= 1.8
    z = 0.24;
elseif x > 1.8 && x <= 2.0
    z = 0.32;
elseif x > 2.0 && x <= 3.0
    z = 0.40;
elseif x > 3.0 && x <= 3.2
    z = 0.35;
elseif x > 3.2 && x <= 3.4
    z = 0.40;
elseif x > 3.4 && x <= 3.6
    z = 0.35;
elseif x > 3.6 && x <= 3.8
    z = 0.40;
elseif x > 3.8 && x <= 4.0
    z = 0.35;
elseif x > 4.0 && x <= 4.5
    z = 0.4;
elseif x > 4.5 && x <= 4.8
    z = 0.32;
elseif x > 4.8 && x <= 5.1
    z = 0.24;
elseif x > 5.1 && x <= 5.4
    z = 0.16;
elseif x > 5.4 && x <= 5.7
    z = 0.08;
elseif x > 5.7
    z = 0.0;
end

end