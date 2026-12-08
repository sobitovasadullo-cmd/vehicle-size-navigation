function arac_ciz(x, y, psi, p, renk)
%ARAC_CIZ  Araci ust gorunumde cizer (yalnizca gorsellestirme)
%   p.gorsel_olcek ile buyutulur; hicbir hesaba girmez.
if nargin < 5, renk = [0.15 0.35 0.75]; end
olc = p.gorsel_olcek;
L = p.L*olc;  B = p.B*olc;
R = [cos(psi) -sin(psi); sin(psi) cos(psi)];
g = R*[-L/2 L/2 L/2 -L/2; -B/2 -B/2 B/2 B/2];
fill(x+g(1,:), y+g(2,:), renk, 'EdgeColor','k', 'LineWidth',1.2);
ok = R*[0.8*L; 0];
plot([x x+ok(1)], [y y+ok(2)], 'r-', 'LineWidth', 2);
end
