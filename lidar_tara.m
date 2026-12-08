function [hx, hy, mesafe, isabet, bos_lin] = lidar_tara(G, x, y, psi, lid, res)
%LIDAR_TARA  2B LiDAR taramasi (gercek doluluk izgarasi uzerinde isin yuruyusu)
%   [hx, hy, mesafe, isabet, bos_lin] = lidar_tara(G, x, y, psi, s.lidar, s.res)
%   G      : gercek harita (true = engel). Robot bunu bilmez; yalnizca
%            sensor modeli kullanir.
%   hx, hy : isabet noktalari (yalnizca isabet eden isinlar) [m]
%   mesafe : tum isinlarin olculen mesafesi [m] (isabet yoksa menzil)
%   isabet : logical, isin bir engele carpti mi
%   bos_lin: isinlarin icinden gectigi (olculen mesafeden 0.15 m oncesine
%            kadar) hucrelerin dogrusal indeksleri -> log-odds bos guncellemesi
%
%   Gurultu YDLidar X2 veri sayfasina gore mesafeyle orantili:
%   %1.5 (<= 6 m), %2 (6-8 m). Isinlar yarim hucre adimla yurutulur.

n  = lid.n_isin;
a  = psi + (0:n-1) * (2*pi/n);
rr = (lid.min : 0.5*res : lid.menzil)';
X  = x + rr * cos(a);
Y  = y + rr * sin(a);
[ny, nx] = size(G);
j = floor(X/res) + 1;  i = floor(Y/res) + 1;
disari = i < 1 | i > ny | j < 1 | j > nx;
i(disari) = 1;  j(disari) = 1;
lin  = i + (j-1)*ny;
dolu = G(lin) | disari;

[isabet, k] = max(dolu, [], 1);
mesafe = lid.menzil * ones(1, n);
mesafe(isabet) = rr(k(isabet))';
% mesafeye orantili gurultu
sig = 0.015 * mesafe;  sig(mesafe > 6) = 0.02 * mesafe(mesafe > 6);
mesafe(isabet) = mesafe(isabet) + sig(isabet) .* randn(1, sum(isabet));
mesafe = min(max(mesafe, lid.min), lid.menzil);

hx = x + mesafe(isabet) .* cos(a(isabet));
hy = y + mesafe(isabet) .* sin(a(isabet));

if nargout >= 5
    % olculen mesafeden 0.15 m oncesine kadar isin "bos" gordu
    sinir = mesafe - 0.15;  sinir(~isabet) = lid.menzil;
    bos = bsxfun(@lt, rr, sinir) & ~disari;
    bos_lin = unique(lin(bos));
end
end
