function Gs = harita_sisir(G, r, res)
%HARITA_SISIR  Engelleri r [m] kadar genisletir (konfigurasyon uzayi)
%   Arac bir nokta gibi planlanabilsin diye her engel, aracin cevrel
%   yaricapi + guvenlik payi kadar buyutulur.
%   Disk bicimli cekirdekle conv2 kullanir (temel MATLAB, toolbox gerekmez).

k = ceil(r/res);
if k <= 0, Gs = G; return; end
[u, v] = meshgrid(-k:k, -k:k);
K = double(u.^2 + v.^2 <= (r/res)^2);
Gs = conv2(double(G), K, 'same') > 0;
end
