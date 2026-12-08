function G = engel_rasterle(G, e, res)
%ENGEL_RASTERLE  Tek bir engeli doluluk izgarasina isler (yerinde gunceller)
%   G   : [ny x nx] logical, true = dolu. Hucre (i,j) merkezi: ((j-0.5)res, (i-0.5)res)
%   e   : engel satiri [tip, xc, yc, a, b, theta]
%         tip 1 = daire      (a = yaricap)
%         tip 2 = dikdortgen (a, b = yari uzunluklar, theta = donme acisi)
%   Yalnizca engelin sinirlayici kutusundaki hucreler test edilir.

[ny, nx] = size(G);
tip = e(1); xc = e(2); yc = e(3); a = e(4); b = e(5); th = e(6);

if tip == 1
    R = a;
else
    R = sqrt(a^2 + b^2);            % donmus dikdortgenin cevrel yaricapi
end

j1 = max(1,  floor((xc - R)/res) + 1);  j2 = min(nx, ceil((xc + R)/res));
i1 = max(1,  floor((yc - R)/res) + 1);  i2 = min(ny, ceil((yc + R)/res));
if j1 > j2 || i1 > i2, return; end

[J, I] = meshgrid(j1:j2, i1:i2);
X = (J - 0.5)*res;  Y = (I - 0.5)*res;

if tip == 1
    ic = (X - xc).^2 + (Y - yc).^2 <= a^2;
else
    dx = X - xc;  dy = Y - yc;
    u =  cos(th)*dx + sin(th)*dy;   % engelin yerel ekseni
    v = -sin(th)*dx + cos(th)*dy;
    ic = abs(u) <= a & abs(v) <= b;
end

blok = G(i1:i2, j1:j2);
G(i1:i2, j1:j2) = blok | ic;
end
