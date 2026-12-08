function ortam = ortam_olustur(s, tohum)
%ORTAM_OLUSTUR  50x50 m acik tarla: her yere dagilmis engeller + hedefler
%   ortam = ortam_olustur(senaryo_ayar('orta'), 7)
%
%   Ayni (s, tohum) her zaman ayni haritayi uretir. Boylece tum
%   planlayici-kontrolcu kombinasyonlari birebir ayni haritada test edilir.
%
%   Cikti alanlari:
%     G          : gercek doluluk izgarasi (true = engel), sinir duvari dahil
%     engeller   : [n x 6] = [tip, xc, yc, a, b, theta] (bkz. engel_rasterle)
%     baslangic, bas_psi, hedefler [n_hedef x 2] (ziyaret sirasina gore)
%     gx, gy     : hucre merkezlerinin koordinatlari
%     doluluk    : gerceklesen engel orani
%     tohum, deneme : kullanilan tohum ve kac yeniden uretim gerektigi

p_ref = arac_parametreleri(s.referans_arac);
r_ref = p_ref.r_govde + s.guvenlik_payi;

for deneme = 1:50
    rng(tohum*100 + deneme - 1);          % alt tohum: hedef bulunamazsa yeni harita
    [G, engeller] = engelleri_yerlestir(s);
    Gs = harita_sisir(G, r_ref, s.res);
    bas_ij = dunya2hucre(s.baslangic, s.res, size(G));
    R = erisim_haritasi(Gs, bas_ij);

    % Hedef adaylari: referans arac icin erisilebilir VE engellerden
    % en az hedef_engel_min uzak hucreler
    Gh = harita_sisir(G, r_ref + s.hedef_engel_min, s.res);
    aday = find(R & ~Gh);
    hedefler = hedef_sec(aday, s, size(G));
    if size(hedefler,1) == s.n_hedef, break; end
end
if size(hedefler,1) < s.n_hedef
    error('ortam_olustur: %d denemede %d hedef yerlestirilemedi', deneme, s.n_hedef);
end

ortam.G         = G;
ortam.engeller  = engeller;
ortam.baslangic = s.baslangic;
ortam.bas_psi   = s.bas_psi;
ortam.hedefler  = en_yakin_komsu_sirala(s.baslangic, hedefler);
ortam.gx        = ((1:size(G,2)) - 0.5) * s.res;
ortam.gy        = ((1:size(G,1)) - 0.5) * s.res;
ortam.res       = s.res;
ic = G(2:end-1, 2:end-1);                 % sinir citi haric
ortam.doluluk   = mean(ic(:));
ortam.yogunluk  = s.yogunluk;
ortam.tohum     = tohum;
ortam.deneme    = deneme;
end

%% ------------------------------------------------------------------------
function [G, E] = engelleri_yerlestir(s)
nx = round(s.alan_x / s.res);  ny = round(s.alan_y / s.res);
G  = false(ny, nx);
E  = zeros(0, 6);
hedef_hucre = s.doluluk * nx * ny;
dolu = 0;  sayac = 0;
while dolu < hedef_hucre && sayac < 5000
    sayac = sayac + 1;
    if rand() < s.daire_orani
        r = s.daire_r(1) + rand()*diff(s.daire_r);
        e = [1, 0, 0, r, 0, 0];  R = r;
    else
        a = 0.5*(s.dikd_uzun(1) + rand()*diff(s.dikd_uzun));
        b = 0.5*(s.dikd_kisa(1) + rand()*diff(s.dikd_kisa));
        e = [2, 0, 0, a, b, rand()*pi];  R = sqrt(a^2 + b^2);
    end
    % Merkez: kenar seridi disinda kalacak sekilde
    e(2) = s.kenar + R + rand()*(s.alan_x - 2*(s.kenar + R));
    e(3) = s.kenar + R + rand()*(s.alan_y - 2*(s.kenar + R));
    % Baslangic bolgesi bos kalsin
    if hypot(e(2)-s.baslangic(1), e(3)-s.baslangic(2)) < s.bas_bos_r + R
        continue
    end
    G = engel_rasterle(G, e, s.res);
    E(end+1, :) = e; %#ok<AGROW>
    dolu = sum(G(:));
end
% Tarla siniri (cit): en distaki hucreler dolu
G([1 end], :) = true;  G(:, [1 end]) = true;
end

%% ------------------------------------------------------------------------
function H = hedef_sec(aday, s, boyut)
H = zeros(0, 2);
if isempty(aday), return; end
sira = aday(randperm(numel(aday)));
for k = 1:numel(sira)
    [i, j] = ind2sub(boyut, sira(k));
    q = [(j-0.5)*s.res, (i-0.5)*s.res];
    if hypot(q(1)-s.baslangic(1), q(2)-s.baslangic(2)) < s.hedef_arasi_min, continue; end
    if ~isempty(H) && min(hypot(H(:,1)-q(1), H(:,2)-q(2))) < s.hedef_arasi_min, continue; end
    H(end+1, :) = q; %#ok<AGROW>
    if size(H,1) == s.n_hedef, return; end
end
end

%% ------------------------------------------------------------------------
function H2 = en_yakin_komsu_sirala(bas, H)
% Ziyaret sirasi: baslangictan itibaren en yakin komsu (tum kombinasyonlar
% icin sabit; sira planlayicinin degil senaryonun parcasi)
H2 = zeros(size(H));  kalan = H;  mev = bas;
for k = 1:size(H,1)
    [~, idx] = min(hypot(kalan(:,1)-mev(1), kalan(:,2)-mev(2)));
    H2(k,:) = kalan(idx,:);  mev = kalan(idx,:);  kalan(idx,:) = [];
end
end
