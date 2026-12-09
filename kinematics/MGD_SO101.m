function [Px, Py, Pz, phi, psi] = MGD_SO101(q1, q2, q3, q4, q5)
%MGD_SO101 Modelul geometric direct al bratului SO-101.
%   Intrari: unghiurile citite de la motoare (conventia servo / LeRobot)
%   Iesiri:  pozitia efectorului in cadrul in care se dau tintele
%            (X inainte, Y stanga, Z sus) si unghiurile phi, psi
%
%   Fata de modelul de la facultate, aici:
%   - se schimba semnul unghiurilor (motoarele numara invers)
%   - varful este cel real al clestelui (acelasi offset ca in MGI)
%   - iesirea este intoarsa in cadrul lumii

% servo -> modelul de la facultate (sensuri inverse pe toate articulatiile)
q1 = -q1; q2 = -q2; q3 = -q3; q4 = -q4; q5 = -q5;

L0 = 0.0388; L1 = 0.0624; L2 = 0.0304; L3 = 0.0542;
L4 = 0.1126; L5 = 0.0280; L6 = 0.1349; L7 = 0.0611;
L8 = 0.0075; L9 = 0.0950;

% lungimile cu care se ajunge pe varful real al clestelui
Lw  = L7 + L9 + 0.004;
L8e = L8 - 0.0244;

T01 = [cos(q1), -sin(q1), 0, 0;
       sin(q1),  cos(q1), 0, L0;
       0,        0,        1, L1;
       0,        0,        0, 1];
T12 = [1, 0,        0,        0;
       0, cos(q2), -sin(q2), L2;
       0, sin(q2),  cos(q2), L3;
       0, 0,        0,        1];
T23 = [1, 0,        0,        0;
       0, cos(q3), -sin(q3), L5;
       0, sin(q3),  cos(q3), L4;
       0, 0,        0,        1];
T34 = [1, 0,        0,        0;
       0, cos(q4), -sin(q4), L6;
       0, sin(q4),  cos(q4), 0;
       0, 0,        0,        1];
T4ef = [cos(q5), 0,  sin(q5),  0;
        0,       1,  0,        Lw;
       -sin(q5), 0,  cos(q5), -L8e;
        0,       0,  0,        1];

T = T01 * T12 * T23 * T34 * T4ef;

% cadrul modelului -> cadrul lumii
Px  =  T(2,4);
Py  = -T(1,4);
Pz  =  T(3,4);
phi = q2 + q3 + q4;
psi = q5;
end
