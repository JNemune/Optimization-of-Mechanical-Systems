clear; clc; close all;

syms T1 T2 T3 T4 T5 T6
syms x1 x2 x3 w1 w2 w3

eqns = [
        T5 + T6 == w3;
        x3 * w3 == 2 * T6;
        T3 + T4 == w2 + T5;
        x2 * w2 + .5 * T5 == T4;
        T1 + T2 == w1 + T3 + T4 + T6;
        x1 * w1 + T3 + 2 * T4 + 3.5 * T6 == 4.5 * T2;
        ];

slv = solve(eqns, [T1, T2, T3, T4, T5, T6]);
latex([T1 == slv.T1; T2 == slv.T2; T3 == slv.T3; T4 == slv.T4; T5 == slv.T5; T6 == slv.T6])

