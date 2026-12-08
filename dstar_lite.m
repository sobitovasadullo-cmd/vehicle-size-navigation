function varargout = dstar_lite(islem, varargin)
%DSTAR_LITE  Artimli (incremental) D* Lite planlayici (Koenig & Likhachev, 2002)
%
%   ds = dstar_lite('baslat', Gs, bas_ij, hedef_ij)
%        Yeni hedef icin aramayi baslatir ve en kisa yolu hesaplar.
%   ds = dstar_lite('guncelle', ds, Gs_yeni, bas_ij)
%        Harita degistiginde (LiDAR yeni engel gordugunde) yalnizca
%        etkilenen hucreleri yeniden hesaplar. Robotun yeni konumu bas_ij.
%   [yol_ij, maliyet] = dstar_lite('yol', ds)
%        Robotun konumundan hedefe hucre dizisi [satir sutun] ve maliyet
%        (hucre birimi; metre icin res ile carpin). Yol yoksa [] ve inf.
%
%   Izgara: 8-komsuluk (duz 1, capraz sqrt(2)), kose kesme yasak,
%   oktil sezgisel. Arama hedeften robota dogru yapilir; robot hareket
%   ettikce yalnizca km anahtar duzeltmesi eklenir (yeniden baslatma yok).
%   Kenar hucreleri her zaman dolu kabul edilir.

switch islem
    case 'baslat'
        [Gs, bas_ij, hedef_ij] = varargin{:};
        varargout{1} = baslat(Gs, bas_ij, hedef_ij);
    case 'guncelle'
        [ds, Gs_yeni, bas_ij] = varargin{:};
        varargout{1} = guncelle(ds, Gs_yeni, bas_ij);
    case 'yol'
        [varargout{1}, varargout{2}] = yol_cikar(varargin{1});
    otherwise
        error('dstar_lite: bilinmeyen islem %s', islem);
end
end

%% =========================================================================
function ds = baslat(Gs, bas_ij, hedef_ij)
[ny, nx] = size(Gs);
Gs([1 end], :) = true;  Gs(:, [1 end]) = true;     % kenar her zaman dolu
ds.Gs  = Gs;  ds.ny = ny;  ds.nx = nx;
ds.g   = inf(ny*nx, 1);
ds.rhs = inf(ny*nx, 1);
ds.inq = false(ny*nx, 1);
ds.kq1 = zeros(ny*nx, 1);  ds.kq2 = zeros(ny*nx, 1);   % kuyruktaki gecerli anahtar
ds.hk1 = zeros(1024,1); ds.hk2 = zeros(1024,1); ds.hc = zeros(1024,1); ds.hn = 0;
ds.km  = 0;
ds.s_bas  = sub2ind([ny nx], bas_ij(1), bas_ij(2));
ds.s_son  = ds.s_bas;
ds.hedef  = sub2ind([ny nx], hedef_ij(1), hedef_ij(2));
ds.genisletilen = 0;          % toplam genisletilen dugum sayisi
ds.son_genisletilen = 0;      % son hesaplamada genisletilen
ds.rhs(ds.hedef) = 0;
% hedefi kuyruga ekle
ds = hesapla(ds, ds.hedef, true);
end

%% =========================================================================
function ds = guncelle(ds, Gs_yeni, bas_ij)
Gs_yeni([1 end], :) = true;  Gs_yeni(:, [1 end]) = true;
s_yeni = sub2ind([ds.ny ds.nx], bas_ij(1), bas_ij(2));
% km duzeltmesi: robot hareket ettikce eski anahtarlar gecerli kalir
ds.km = ds.km + oktil(ds.s_son, s_yeni, ds.ny);
ds.s_son = s_yeni;  ds.s_bas = s_yeni;
degisen = find(xor(ds.Gs(:), Gs_yeni(:)));
ds.Gs = Gs_yeni;
if isempty(degisen)
    ds = hesapla(ds, [], false);
    return
end
% Degisen hucre ve 8 komsusu: kenar maliyetleri (kose kesme dahil) degisir
ny = ds.ny;
ofs = [0, -1, 1, -ny, ny, -ny-1, -ny+1, ny-1, ny+1];
etk = bsxfun(@plus, degisen(:), ofs);
etk = unique(etk(:));
etk = etk(etk >= 1 & etk <= ds.ny*ds.nx);
ds = hesapla(ds, etk, false);
end

%% =========================================================================
function ds = hesapla(ds, guncellenecek, ilk)
% ComputeShortestPath. Kuyruk ve durumlar yerel degiskenlerde tutulur
% (MATLAB ve Octave'da fonksiyon cagrisi basina kopyalama olmasin diye).
ny = ds.ny;  nx = ds.nx;
B = ds.Gs;  g = ds.g;  rhs = ds.rhs;  inq = ds.inq;  kq1 = ds.kq1;  kq2 = ds.kq2;
hk1 = ds.hk1; hk2 = ds.hk2; hc = ds.hc; hn = ds.hn;
km = ds.km;  sb = ds.s_bas;  hedef = ds.hedef;
dr  = [-1 1 0 0 -1 -1 1 1];  dc = [0 0 -1 1 -1 1 -1 1];
off = dr + dc*ny;
cst = [1 1 1 1 sqrt(2) sqrt(2) sqrt(2) sqrt(2)];
r_sb = mod(sb-1, ny) + 1;  c_sb = floor((sb-1)/ny) + 1;
EPS = 1e-9;
say = 0;

if ilk
    liste = hedef;              % yalnizca hedefi kuyruga ekle
else
    liste = guncellenecek(:);
end

% ---- Bekleyen UpdateVertex islemleri ----
for ii = 1:numel(liste)
    u = liste(ii);
    % -- UpdateVertex(u) --
    if u ~= hedef
        ru = mod(u-1, ny) + 1;  cu = floor((u-1)/ny) + 1;
        if ru > 1 && ru < ny && cu > 1 && cu < nx
            if B(u)
                rhs(u) = inf;
            else
                en = inf;
                for kk = 1:8
                    v = u + off(kk);
                    if B(v), continue; end
                    if kk > 4 && (B(u + dr(kk)) || B(u + dc(kk)*ny)), continue; end
                    val = cst(kk) + g(v);
                    if val < en, en = val; end
                end
                rhs(u) = en;
            end
        end
    end
    if inq(u), inq(u) = false; end
    if g(u) ~= rhs(u)
        ru = mod(u-1, ny) + 1;  cu = floor((u-1)/ny) + 1;
        a1 = abs(ru - r_sb);  a2 = abs(cu - c_sb);
        hh = (a1 + a2) + (sqrt(2) - 2)*min(a1, a2);
        mu = min(g(u), rhs(u));
        pk1 = mu + hh + km;  pk2 = mu;  pu = u;
        % -- kuyruga ekle (pk1, pk2, pu) --
    hn = hn + 1;
    if hn > numel(hk1)
        hk1(2*hn) = 0; hk2(2*hn) = 0; hc(2*hn) = 0;
    end
    inq(pu) = true; kq1(pu) = pk1; kq2(pu) = pk2;
    p = hn;
    while p > 1
        q = floor(p/2);
        if pk1 < hk1(q) - EPS || (abs(pk1-hk1(q)) <= EPS && pk2 < hk2(q) - EPS)
            hk1(p) = hk1(q); hk2(p) = hk2(q); hc(p) = hc(q); p = q;
        else
            break
        end
    end
    hk1(p) = pk1; hk2(p) = pk2; hc(p) = pu;
    end
end

% ---- Ana dongu ----
while true
    % gecersiz (eski) kuyruk basini temizle
    while hn > 0
        u = hc(1);
        if inq(u) && hk1(1) == kq1(u) && hk2(1) == kq2(u), break; end
        % -- kuyruk basini cikar --
        lk1 = hk1(hn); lk2 = hk2(hn); lc = hc(hn);
        hn = hn - 1;
        if hn > 0
            p = 1;
            while true
                q = 2*p;
                if q > hn, break; end
                if q < hn && (hk1(q+1) < hk1(q) - EPS || (abs(hk1(q+1)-hk1(q)) <= EPS && hk2(q+1) < hk2(q) - EPS))
                    q = q + 1;
                end
                if hk1(q) < lk1 - EPS || (abs(hk1(q)-lk1) <= EPS && hk2(q) < lk2 - EPS)
                    hk1(p) = hk1(q); hk2(p) = hk2(q); hc(p) = hc(q); p = q;
                else
                    break
                end
            end
            hk1(p) = lk1; hk2(p) = lk2; hc(p) = lc;
        end
    end
    % robotun anahtari
    m = min(g(sb), rhs(sb));
    ks1 = m + km;  ks2 = m;      % h(sb,sb) = 0
    if hn == 0
        break
    end
    tk1 = hk1(1); tk2 = hk2(1);
    kucuk = tk1 < ks1 - EPS || (abs(tk1-ks1) <= EPS && tk2 < ks2 - EPS);
    if ~kucuk && rhs(sb) == g(sb)
        break
    end
    % kuyruk basini al
    u = hc(1);  k1o = hk1(1);  k2o = hk2(1);
    % -- kuyruk basini cikar --
    lk1 = hk1(hn); lk2 = hk2(hn); lc = hc(hn);
    hn = hn - 1;
    if hn > 0
        p = 1;
        while true
            q = 2*p;
            if q > hn, break; end
            if q < hn && (hk1(q+1) < hk1(q) - EPS || (abs(hk1(q+1)-hk1(q)) <= EPS && hk2(q+1) < hk2(q) - EPS))
                q = q + 1;
            end
            if hk1(q) < lk1 - EPS || (abs(hk1(q)-lk1) <= EPS && hk2(q) < lk2 - EPS)
                hk1(p) = hk1(q); hk2(p) = hk2(q); hc(p) = hc(q); p = q;
            else
                break
            end
        end
        hk1(p) = lk1; hk2(p) = lk2; hc(p) = lc;
    end
    inq(u) = false;
    say = say + 1;
    % yeni anahtar
    ru = mod(u-1, ny) + 1;  cu = floor((u-1)/ny) + 1;
    a1 = abs(ru - r_sb);  a2 = abs(cu - c_sb);
    hh = (a1 + a2) + (sqrt(2) - 2)*min(a1, a2);
    mu = min(g(u), rhs(u));
    kn1 = mu + hh + km;  kn2 = mu;
    if k1o < kn1 - EPS || (abs(k1o-kn1) <= EPS && k2o < kn2 - EPS)
        % anahtar eskimis: yeniden ekle
        pk1 = kn1; pk2 = kn2; pu = u;
        % -- kuyruga ekle (pk1, pk2, pu) --
        hn = hn + 1;
        if hn > numel(hk1)
            hk1(2*hn) = 0; hk2(2*hn) = 0; hc(2*hn) = 0;
        end
        inq(pu) = true; kq1(pu) = pk1; kq2(pu) = pk2;
        p = hn;
        while p > 1
            q = floor(p/2);
            if pk1 < hk1(q) - EPS || (abs(pk1-hk1(q)) <= EPS && pk2 < hk2(q) - EPS)
                hk1(p) = hk1(q); hk2(p) = hk2(q); hc(p) = hc(q); p = q;
            else
                break
            end
        end
        hk1(p) = pk1; hk2(p) = pk2; hc(p) = pu;
    elseif g(u) > rhs(u)
        g(u) = rhs(u);
        komsu = u + off;
        for ii = 1:8
            u = komsu(ii);
            % -- UpdateVertex(u) --
            if u ~= hedef
                ru = mod(u-1, ny) + 1;  cu = floor((u-1)/ny) + 1;
                if ru > 1 && ru < ny && cu > 1 && cu < nx
                    if B(u)
                        rhs(u) = inf;
                    else
                        en = inf;
                        for kk = 1:8
                            v = u + off(kk);
                            if B(v), continue; end
                            if kk > 4 && (B(u + dr(kk)) || B(u + dc(kk)*ny)), continue; end
                            val = cst(kk) + g(v);
                            if val < en, en = val; end
                        end
                        rhs(u) = en;
                    end
                end
            end
            if inq(u), inq(u) = false; end
            if g(u) ~= rhs(u)
                ru = mod(u-1, ny) + 1;  cu = floor((u-1)/ny) + 1;
                a1 = abs(ru - r_sb);  a2 = abs(cu - c_sb);
                hh = (a1 + a2) + (sqrt(2) - 2)*min(a1, a2);
                mu = min(g(u), rhs(u));
                pk1 = mu + hh + km;  pk2 = mu;  pu = u;
                % -- kuyruga ekle (pk1, pk2, pu) --
            hn = hn + 1;
            if hn > numel(hk1)
                hk1(2*hn) = 0; hk2(2*hn) = 0; hc(2*hn) = 0;
            end
            inq(pu) = true; kq1(pu) = pk1; kq2(pu) = pk2;
            p = hn;
            while p > 1
                q = floor(p/2);
                if pk1 < hk1(q) - EPS || (abs(pk1-hk1(q)) <= EPS && pk2 < hk2(q) - EPS)
                    hk1(p) = hk1(q); hk2(p) = hk2(q); hc(p) = hc(q); p = q;
                else
                    break
                end
            end
            hk1(p) = pk1; hk2(p) = pk2; hc(p) = pu;
            end
        end
    else
        g(u) = inf;
        komsu = [u, u + off];
        for ii = 1:9
            u = komsu(ii);
            % -- UpdateVertex(u) --
            if u ~= hedef
                ru = mod(u-1, ny) + 1;  cu = floor((u-1)/ny) + 1;
                if ru > 1 && ru < ny && cu > 1 && cu < nx
                    if B(u)
                        rhs(u) = inf;
                    else
                        en = inf;
                        for kk = 1:8
                            v = u + off(kk);
                            if B(v), continue; end
                            if kk > 4 && (B(u + dr(kk)) || B(u + dc(kk)*ny)), continue; end
                            val = cst(kk) + g(v);
                            if val < en, en = val; end
                        end
                        rhs(u) = en;
                    end
                end
            end
            if inq(u), inq(u) = false; end
            if g(u) ~= rhs(u)
                ru = mod(u-1, ny) + 1;  cu = floor((u-1)/ny) + 1;
                a1 = abs(ru - r_sb);  a2 = abs(cu - c_sb);
                hh = (a1 + a2) + (sqrt(2) - 2)*min(a1, a2);
                mu = min(g(u), rhs(u));
                pk1 = mu + hh + km;  pk2 = mu;  pu = u;
                % -- kuyruga ekle (pk1, pk2, pu) --
            hn = hn + 1;
            if hn > numel(hk1)
                hk1(2*hn) = 0; hk2(2*hn) = 0; hc(2*hn) = 0;
            end
            inq(pu) = true; kq1(pu) = pk1; kq2(pu) = pk2;
            p = hn;
            while p > 1
                q = floor(p/2);
                if pk1 < hk1(q) - EPS || (abs(pk1-hk1(q)) <= EPS && pk2 < hk2(q) - EPS)
                    hk1(p) = hk1(q); hk2(p) = hk2(q); hc(p) = hc(q); p = q;
                else
                    break
                end
            end
            hk1(p) = pk1; hk2(p) = pk2; hc(p) = pu;
            end
        end
    end
end

ds.g = g; ds.rhs = rhs; ds.inq = inq; ds.kq1 = kq1; ds.kq2 = kq2;
ds.hk1 = hk1; ds.hk2 = hk2; ds.hc = hc; ds.hn = hn;
ds.son_genisletilen = say;
ds.genisletilen = ds.genisletilen + say;
end

%% =========================================================================
function [yol_ij, maliyet] = yol_cikar(ds)
ny = ds.ny;
s = ds.s_bas;
if isinf(ds.g(s)) && isinf(ds.rhs(s))
    yol_ij = []; maliyet = inf; return
end
dr  = [-1 1 0 0 -1 -1 1 1];  dc = [0 0 -1 1 -1 1 -1 1];
off = dr + dc*ny;
cst = [1 1 1 1 sqrt(2) sqrt(2) sqrt(2) sqrt(2)];
B = ds.Gs;  g = ds.g;
yol = s;  maliyet = 0;
for adim = 1:(ds.ny*ds.nx)
    if s == ds.hedef, break; end
    en = inf; sn = 0; cn = 0;
    for k = 1:8
        v = s + off(k);
        if B(v), continue; end
        if k > 4 && (B(s + dr(k)) || B(s + dc(k)*ny)), continue; end
        val = cst(k) + g(v);
        if val < en, en = val; sn = v; cn = cst(k); end
    end
    if sn == 0 || isinf(en)
        yol_ij = []; maliyet = inf; return
    end
    s = sn;  maliyet = maliyet + cn;
    yol(end+1) = s; %#ok<AGROW>
end
[r, c] = ind2sub([ds.ny ds.nx], yol(:));
yol_ij = [r, c];
end

%% =========================================================================
function h = oktil(a, b, ny)
ra = mod(a-1, ny) + 1;  ca = floor((a-1)/ny) + 1;
rb = mod(b-1, ny) + 1;  cb = floor((b-1)/ny) + 1;
d1 = abs(ra-rb);  d2 = abs(ca-cb);
h = (d1 + d2) + (sqrt(2) - 2)*min(d1, d2);
end
