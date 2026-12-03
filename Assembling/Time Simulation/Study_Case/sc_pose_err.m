function e = sc_pose_err(Tdes, T)
% SC_POSE_ERR  6x1 pose error [p_des - p ; axis-angle of R_des*R'].
R = Tdes(1:3,1:3)*T(1:3,1:3).';
c = max(-1,min(1,(trace(R)-1)/2));
th = acos(c);
if th < 1e-9
    S = 0.5*(R-R.');
    w = [S(3,2); S(1,3); S(2,1)];
else
    S = (R-R.')/(2*sin(th));
    w = th*[S(3,2); S(1,3); S(2,1)];
end
e = [Tdes(1:3,4)-T(1:3,4); w];
end
