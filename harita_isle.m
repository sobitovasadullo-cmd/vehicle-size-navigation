function [Gb, Gsb, n_yeni] = harita_isle(Gb, Gsb, hx, hy, disk_ofs, res)
%HARITA_ISLE  LiDAR isabetlerini bilinen haritaya isler (artimli sisirme)
%   Gb     : bilinen ham harita (true = gorulmus engel hucresi)
%   Gsb    : bilinen sisirilmis harita (planlayicilarin kullandigi)
%   disk_ofs : [di dj] sisirme diski ofsetleri (disk_ofsetleri ile)
%   n_yeni : bu taramada ilk kez gorulen engel hucresi sayisi
%   Tum haritayi yeniden sisirmek yerine yalnizca yeni hucrelerin
%   cevresine disk "damgalanir" (50x50 m haritada cok daha hizli).

[ny, nx] = size(Gb);
j = floor(hx(:)/res) + 1;  i = floor(hy(:)/res) + 1;
ic = i >= 1 & i <= ny & j >= 1 & j <= nx;
lin = unique(i(ic) + (j(ic)-1)*ny);
lin = lin(~Gb(lin));
n_yeni = numel(lin);
if n_yeni == 0, return; end
Gb(lin) = true;
[ii, jj] = ind2sub([ny nx], lin);
I = bsxfun(@plus, ii, disk_ofs(:,1)');
J = bsxfun(@plus, jj, disk_ofs(:,2)');
ok = I >= 1 & I <= ny & J >= 1 & J <= nx;
Gsb(I(ok) + (J(ok)-1)*ny) = true;
end
