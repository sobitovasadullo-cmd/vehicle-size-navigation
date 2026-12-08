function [yol, bilgi] = rrt_yildiz(Gs, bas, hedef, res, a)
%RRT_YILDIZ  RRT* yol planlayici (Karaman & Frazzoli, 2011)
%   [yol, bilgi] = rrt_yildiz(Gs, bas, hedef, res, planlayici_ayar('rrtstar'))
%   Gs    : sisirilmis doluluk izgarasi (true = gecilemez)
%   bas, hedef : [x y] [m]
%   yol   : [n x 2] [m]; bulunamazsa []
%   bilgi : iter, n_dugum, maliyet, sure, ilk_iter, ilk_sure, basari
%
%   Algoritma: rastgele ornekle -> en yakin dugum -> 'adim' kadar ilerle ->
%   yakin dugumler arasindan en dusuk maliyetli ebeveyni sec ->
%   yakin dugumleri yeniden bagla (rewire). Yeniden baglanan dugumun
%   alt agacinin maliyetleri de guncellenir.

t0 = tic;
[ny, nx] = size(Gs);
Xmax = nx*res;  Ymax = ny*res;
N = a.max_iter + 1;
X = zeros(N, 2);  ebe = zeros(N, 1);  mal = zeros(N, 1);
X(1,:) = bas;  n = 1;

bilgi = struct('iter',0,'n_dugum',1,'maliyet',inf,'sure',0, ...
               'ilk_iter',NaN,'ilk_sure',NaN,'basari',false);
yol = [];
if dolu_mu(Gs, bas, res) || dolu_mu(Gs, hedef, res), bilgi.sure = toc(t0); return; end

% Dogrudan gorus varsa agac kurmaya gerek yok
if segment_serbest(Gs, bas, hedef, res)
    yol = [bas; hedef];
    bilgi.maliyet = hypot(hedef(1)-bas(1), hedef(2)-bas(2));
    bilgi.ilk_iter = 0; bilgi.ilk_sure = toc(t0); bilgi.basari = true; bilgi.sure = toc(t0);
    return
end

% Yeniden baglama yaricapi katsayisi: gamma > 2(1+1/d)^(1/d) (mu(Xbos)/zeta_d)^(1/d), d=2
if isempty(a.gamma)
    mu_bos = mean(~Gs(:)) * Xmax * Ymax;
    gamma = 1.1 * 2*sqrt(1.5) * sqrt(mu_bos/pi);
else
    gamma = a.gamma;
end

hedef_dugumleri = zeros(0,1);     % hedefe dogrudan baglanabilen dugumler
for it = 1:a.max_iter
    if toc(t0) > a.sure_max, break; end

    % 1) Ornekleme
    if rand() < a.hedef_bias
        q = hedef;
    else
        q = [rand()*Xmax, rand()*Ymax];
    end

    % 2) En yakin dugum ve yonlendirme
    d2 = (X(1:n,1)-q(1)).^2 + (X(1:n,2)-q(2)).^2;
    [dmin2, iy] = min(d2);
    d = sqrt(dmin2);
    if d < 1e-9, continue; end
    if d > a.adim
        q = X(iy,:) + (q - X(iy,:)) * (a.adim/d);
    end
    if dolu_mu(Gs, q, res), continue; end
    if ~segment_serbest(Gs, X(iy,:), q, res), continue; end

    % 3) Yakin dugumler ve en iyi ebeveyn
    r = min(gamma*sqrt(log(n+1)/(n+1)), a.adim);
    dq = sqrt((X(1:n,1)-q(1)).^2 + (X(1:n,2)-q(2)).^2);
    yakin = find(dq <= r);
    en_iyi = iy;  en_mal = mal(iy) + dq(iy);
    for k = yakin(:)'
        c = mal(k) + dq(k);
        if c < en_mal - 1e-12 && segment_serbest(Gs, X(k,:), q, res)
            en_iyi = k;  en_mal = c;
        end
    end

    n = n + 1;
    X(n,:) = q;  ebe(n) = en_iyi;  mal(n) = en_mal;

    % 4) Yeniden baglama
    for k = yakin(:)'
        if k == en_iyi, continue; end
        c = en_mal + dq(k);
        if c < mal(k) - 1e-12 && segment_serbest(Gs, q, X(k,:), res)
            fark = mal(k) - c;
            ebe(k) = n;  mal(k) = c;
            % alt agacin maliyetlerini guncelle
            % (her seviye tek vektorel islemle bulunur)
            kuyruk = find(ebe(1:n) == k);
            while ~isempty(kuyruk)
                mal(kuyruk) = mal(kuyruk) - fark;
                kuyruk = find(ismember(ebe(1:n), kuyruk));
            end
        end
    end

    % 5) Hedefe baglanti
    dh = hypot(hedef(1)-q(1), hedef(2)-q(2));
    if dh <= a.adim && segment_serbest(Gs, q, hedef, res)
        hedef_dugumleri(end+1,1) = n; %#ok<AGROW>
        if isnan(bilgi.ilk_iter)
            bilgi.ilk_iter = it;  bilgi.ilk_sure = toc(t0);
        end
        if a.ilk_cozumde_dur, break; end
    end
end
bilgi.iter = it;  bilgi.n_dugum = n;

% En iyi cozum (yeniden baglamalar sonrasi guncel maliyetlerle)
if ~isempty(hedef_dugumleri)
    c = mal(hedef_dugumleri) + hypot(hedef(1)-X(hedef_dugumleri,1), hedef(2)-X(hedef_dugumleri,2));
    [bilgi.maliyet, ib] = min(c);
    k = hedef_dugumleri(ib);
    yol = hedef;
    while k ~= 0
        yol = [X(k,:); yol]; %#ok<AGROW>
        k = ebe(k);
    end
    bilgi.basari = true;
end
bilgi.sure = toc(t0);
end

function d = dolu_mu(Gs, q, res)
[ny, nx] = size(Gs);
j = floor(q(1)/res) + 1;  i = floor(q(2)/res) + 1;
d = i < 1 || i > ny || j < 1 || j > nx || Gs(i, j);
end
