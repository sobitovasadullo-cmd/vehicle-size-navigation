function dX = arac_dinamigi_4x4(X, u, p)
%ARAC_DINAMIGI_4X4  Diferansiyel surus + birinci dereceden motor gecikmesi
%   X = [x; y; psi; v; omega],  u = [v_sol; v_sag]
%   Tezdeki modelle ayni (her iki arac sinifi icin).
v_ref = (u(1) + u(2)) / 2;
w_ref = (u(2) - u(1)) / p.W;
dX = [X(4)*cos(X(3));
      X(4)*sin(X(3));
      X(5);
      (v_ref - X(4)) / p.tau;
      (w_ref - X(5)) / p.tau];
end
