function qposcnt = eqep_count(theta_mech, P)
%EQEP_COUNT  Quadrature encoder + F280025C eQEP position counter.
%  QPOSCNT counts 0 ... CPR-1 (QPOSMAX = CPR-1, reset on max), and reads 0
%  at power-up, i.e. its zero is NOT related to the rotor magnet position.
%  That is why the controller has to align the rotor before closing the
%  loop (exactly as on the real board).
%#codegen

cnt = floor((theta_mech - P.mot.thm0)/(2*pi)*P.qep.CPR);
qposcnt = mod(cnt, P.qep.CPR);
end
