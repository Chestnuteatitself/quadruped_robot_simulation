function joint_angle_limit_warn(legID, jointID)
%#codegen
% legID   : 1~4
% jointID : 1~3

warning("Leg %d joint %d angle limit reached", legID, jointID);

end
