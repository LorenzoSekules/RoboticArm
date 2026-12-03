function [T, P] = sc_fk(q, robot)
% SC_FK  DH forward kinematics of the 7-DOF arm (same model as Robotic_Arm_traj.m).
% T: base->EE transform, P: 3x8 joint positions (column 1 = arm base).
T = robot.baseT;
P = zeros(3,8);
P(:,1) = T(1:3,4);
for i = 1:7
    ct = cos(q(i)); st = sin(q(i));
    ca = cos(robot.alpha(i)); sa = sin(robot.alpha(i));
    A = [ct, -st*ca,  st*sa, robot.a(i)*ct;
         st,  ct*ca, -ct*sa, robot.a(i)*st;
          0,     sa,     ca, robot.d(i);
          0,      0,      0, 1];
    T = T*A;
    P(:,i+1) = T(1:3,4);
end
end
