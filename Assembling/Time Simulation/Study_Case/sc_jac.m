function J = sc_jac(q, robot)
% SC_JAC  6x7 geometric Jacobian (base frame) by central differences.
h  = 1e-6;
T0 = sc_fk(q,robot);
R0 = T0(1:3,1:3);
J  = zeros(6,7);
for i = 1:7
    qp = q; qm = q; qp(i) = qp(i)+h; qm(i) = qm(i)-h;
    Tp = sc_fk(qp,robot); Tm = sc_fk(qm,robot);
    J(1:3,i) = (Tp(1:3,4)-Tm(1:3,4))/(2*h);
    W = ((Tp(1:3,1:3)-Tm(1:3,1:3))/(2*h))*R0.';
    W = 0.5*(W-W.');
    J(4:6,i) = [W(3,2); W(1,3); W(2,1)];
end
end
