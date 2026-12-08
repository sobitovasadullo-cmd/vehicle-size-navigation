function [L, Gb, Gsb, n_yeni] = harita_logodds(L, Gb, Gsb, hx, hy, bos_lin, sabit, r_sis, disk_ofs, res)
%HARITA_LOGODDS  Log-odds doluluk haritasi guncellemesi (artimli sisirme ile)
%   L      : log-odds haritasi (0 = bilinmiyor, bos varsayilir)
%   Gb     : bilinen ham harita (L > esik)  -> engel
%   Gsb    : bilinen sisirilmis harita (planlayicilarin kullandigi)
%   hx, hy : bu taramanin isabet noktalari [m]
%   bos_lin: isinlarin icinden gectigi hucreler
%   sabit  : her zaman dolu kalan hucreler (tarla siniri)
%   n_yeni : bu taramada dolu hale gelen hucre sayisi (yeniden planlama tetigi)
%
%   Bir hucreye isin carparsa L artar; bir isin icinden gecerse L azalir.
%   Gurultu yuzunden bos alana dusen "hayalet" noktalar sonraki taramalarda
%   silinir; gercek engeller surekli isabet aldigi icin dolu kalir.
%   Ilk isabet tek basina esigi asar (guvenlik icin gecikmesiz tespit).

L_DOLU = 0.85;  L_BOS = 0.4;  L_MIN = -2.0;  L_MAX = 3.5;  ESIK = 0.5;
[ny, nx] = size(L);

j = floor(hx(:)/res) + 1;  i = floor(hy(:)/res) + 1;
ic = i >= 1 & i <= ny & j >= 1 & j <= nx;
isa = unique(i(ic) + (j(ic)-1)*ny);
bos = setdiff(bos_lin(:), isa);

L(bos) = max(L(bos) - L_BOS, L_MIN);
L(isa) = min(L(isa) + L_DOLU, L_MAX);

dokunulan = [isa; bos];
yeni_dolu = L(dokunulan) > ESIK | sabit(dokunulan);
eski = Gb(dokunulan);
dolu_oldu = dokunulan(yeni_dolu & ~eski);
bos_oldu  = dokunulan(~yeni_dolu & eski);
Gb(dolu_oldu) = true;
Gb(bos_oldu)  = false;
n_yeni = numel(dolu_oldu);

% Yeni dolu hucreler: disk damgala
if n_yeni > 0
    [ii, jj] = ind2sub([ny nx], dolu_oldu);
    I = bsxfun(@plus, ii, disk_ofs(:,1)');
    J = bsxfun(@plus, jj, disk_ofs(:,2)');
    ok = I >= 1 & I <= ny & J >= 1 & J <= nx;
    Gsb(I(ok) + (J(ok)-1)*ny) = true;
end
% Bosalan hucreler: cevrelerindeki sisirmeyi yerel olarak yeniden hesapla
if ~isempty(bos_oldu)
    [ii, jj] = ind2sub([ny nx], bos_oldu);
    k = ceil(r_sis/res);
    i1 = max(1, min(ii)-k);  i2 = min(ny, max(ii)+k);
    j1 = max(1, min(jj)-k);  j2 = min(nx, max(jj)+k);
    % pencere kenarindaki dolu hucrelerin etkisi icin k kadar genis hesapla
    a1 = max(1, i1-k);  a2 = min(ny, i2+k);  b1 = max(1, j1-k);  b2 = min(nx, j2+k);
    yerel = harita_sisir(Gb(a1:a2, b1:b2), r_sis, res);
    Gsb(i1:i2, j1:j2) = yerel(i1-a1+1 : i2-a1+1, j1-b1+1 : j2-b1+1);
end
end
