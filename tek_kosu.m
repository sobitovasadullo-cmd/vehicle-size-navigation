function S = tek_kosu(ortam, s, p, plan_tur, kont_tur, tohum, kayit)
%TEK_KOSU  Bir gorev simulasyonu: bilinmeyen harita + LiDAR + planlayici + kontrolcu
%   S = tek_kosu(ortam, s, p, 'rrtstar'|'dstarlite', 'purepursuit'|'mpc', tohum, kayit)
%   ortam : ortam_olustur(...) ciktisi (gercek harita; robot bilmez)
%   s     : senaryo_ayar(...)
%   p     : arac_parametreleri(...)
%   kayit : true -> yorunge, plan olaylari ve bilinen harita S icinde saklanir
%
%   Dongu (her dt):
%     1) LiDAR taramasi (her 0.2 m ilerlemede veya 0.5 s'de bir) -> bilinen harita
%     2) Yol yeni bir engelle kesildiyse yeniden planla (her iki planlayici icin ayni kural)
%     3) Hedefe ulasildiysa siradakine gec ve planla
%     4) Kontrolcu -> tekerlek hizlari -> RK4
%     5) Gercek haritada carpisma kontrolu (arac govdesi)
%   Planlama suresi duvar saati ile olculur; simulasyon zamanina eklenmez
%   (ayri metrik olarak raporlanir).

if nargin < 7, kayit = true; end
rng(tohum);
res = s.res;  dt = s.dt;
r_sis = p.r_govde + s.guvenlik_payi;
disk  = disk_ofsetleri(r_sis, res);
[ny, nx] = size(ortam.G);

% Bilinen harita: baslangicta yalnizca tarla siniri (cit) biliniyor
Gb = false(ny, nx);  Gb([1 end], :) = true;  Gb(:, [1 end]) = true;
sabit = Gb;                  % sinir citi her zaman dolu
Lmap = zeros(ny, nx);        % log-odds doluluk haritasi
Gsb = harita_sisir(Gb, r_sis, res);

pa = planlayici_ayar(plan_tur);
c  = kontrol_ayar(kont_tur, p, dt);
H  = ortam.hedefler;  nh = size(H, 1);
tur = [ortam.baslangic; H];
tur_L = sum(hypot(diff(tur(:,1)), diff(tur(:,2))));
t_max = 3*tur_L/c.v_ref + 120;
Nmax  = ceil(t_max/dt);
tol_hedef = max(0.3, p.L/2);

X = [ortam.baslangic(:); ortam.bas_psi; 0; 0];
LOG = nan(Nmax, 9);       % t x y psi e_y e_psi w hiza hesap
P   = zeros(0, 6);        % t x y sure neden is_yuku   (neden: 1 bas, 2 hedef, 3 kesildi, 4 sikisma, 5 tekrar)
yollar = {};
ATL = zeros(0, 5);        % atlama olaylari: t hedef neden(1 yol yok, 2 sikisma) x y
hi = 1;  ulasilan = 0;  atlanan = 0;  durum = 'zaman_asimi';
pdurum = [];  kd = [];  ref = [];  yol = [];
son_tarama = [inf inf];  t_tarama = -inf;
t_deneme = -inf;          % son basarisiz plan denemesinin zamani
ilr_xy = X(1:2)';  ilr_t = 0;  sikisma_say = 0;  basarisiz = 0;
plan_neden = 1;

for k = 1:Nmax
    t = (k-1)*dt;

    % ---- 1) LiDAR ----
    if hypot(X(1)-son_tarama(1), X(2)-son_tarama(2)) >= s.lidar.aralik || t - t_tarama >= 0.5
        [hx, hy, ~, ~, bos_lin] = lidar_tara(ortam.G, X(1), X(2), X(3), s.lidar, res);
        [Lmap, Gb, Gsb, n_yeni] = harita_logodds(Lmap, Gb, Gsb, hx, hy, bos_lin, sabit, r_sis, disk, res);
        son_tarama = X(1:2)';  t_tarama = t;
        if n_yeni > 0 && ~isempty(yol) && plan_neden == 0
            Gp = ego_temizle(Gsb, Gb, X, r_sis, p.r_govde, res);
            i_y = 1;  if ~isempty(kd), i_y = kd.i; end
            if yol_kesildi(Gp, yol, ref, i_y, res), plan_neden = 3; end
        end
    end

    % ---- 2) Hedef kontrolu ----
    if hypot(X(1)-H(hi,1), X(2)-H(hi,2)) < tol_hedef
        ulasilan = ulasilan + 1;
        [hi, durum, plan_neden, sikisma_say, basarisiz] = sonraki_hedef(hi, nh);
        if strcmp(durum, 'bitti'), durum = 'basari'; break; end
        ilr_xy = X(1:2)';  ilr_t = t;
    end

    % ---- 3) Planlama ----
    % Basarisiz plandan sonra hemen tekrar deneme: robot durur, en az 1 s
    % (yeni LiDAR taramalari gelene kadar) bekler. 5 basarisiz denemede
    % (yaklasik 5 s) hedef atlanir.
    if plan_neden == 5 && t - t_deneme < 1.0
        plan_hazir = false;
    else
        plan_hazir = plan_neden > 0;
    end
    if plan_hazir
        Gp = ego_temizle(Gsb, Gb, X, r_sis, p.r_govde, res);
        [yol_y, b, pdurum] = planla(pa, pdurum, Gp, X(1:2)', H(hi,:), res);
        P(end+1, :) = [t X(1) X(2) b.sure plan_neden b.is_yuku]; %#ok<AGROW>
        if b.basari
            yol = yol_y;  ref = referans_hazirla(yol, 0.05, 0.5);
            kd = [];  basarisiz = 0;  plan_neden = 0;
            if kayit, yollar{end+1} = yol; end %#ok<AGROW>
        else
            basarisiz = basarisiz + 1;  plan_neden = 5;  t_deneme = t;
            yol = [];  ref = [];
            if basarisiz >= 5          % ~5 s boyunca yol yok: atla
                atlanan = atlanan + 1;  ATL(end+1,:) = [t hi 1 X(1) X(2)]; %#ok<AGROW>
                [hi, durum, plan_neden, sikisma_say, basarisiz] = sonraki_hedef(hi, nh);
                if strcmp(durum, 'bitti'), durum = 'eksik'; break; end
            end
        end
    end

    % ---- 4) Kontrol ----
    if isempty(ref)
        u = [0; 0];  b = struct('e_y',NaN,'e_psi',NaN,'w_komut',0,'hiza',0,'sure',0);
    else
        [u, kd, b] = kontrol_adim(c, kd, X, ref, p);
    end
    LOG(k, :) = [t X(1) X(2) X(3) b.e_y b.e_psi b.w_komut b.hiza b.sure];

    % ---- 5) Dinamik ve carpisma ----
    X = rk4_adim(X, u, p, dt);
    if carpisma_var(ortam.G, X, p, res)
        durum = 'carpisma';  break
    end

    % ---- 6) Sikisma bekcisi (20 s'de 0.3 m'den az ilerleme) ----
    if t - ilr_t >= 20
        if hypot(X(1)-ilr_xy(1), X(2)-ilr_xy(2)) < 0.3
            sikisma_say = sikisma_say + 1;
            if sikisma_say >= 2
                atlanan = atlanan + 1;  ATL(end+1,:) = [t hi 2 X(1) X(2)]; %#ok<AGROW>
                [hi, durum, plan_neden, sikisma_say, basarisiz] = sonraki_hedef(hi, nh);
                if strcmp(durum, 'bitti'), durum = 'eksik'; break; end
            else
                plan_neden = 4;
            end
        end
        ilr_xy = X(1:2)';  ilr_t = t;
    end
end
if strcmp(durum, 'devam'), durum = 'zaman_asimi'; end
if strcmp(durum, 'basari') && atlanan > 0, durum = 'eksik'; end   % son hedefe ulasti ama arada hedef atladi

%% ---- Metrikler ----
LOG = LOG(1:k, :);
LOG = LOG(~isnan(LOG(:,1)), :);              % dongu kayittan once kirildiysa son satir bos
iz  = ~isnan(LOG(:,5)) & LOG(:,8) == 0;     % hizalama modu disindaki takip adimlari
S.durum      = durum;
S.basari     = strcmp(durum, 'basari');
S.carpisma   = strcmp(durum, 'carpisma');
S.ulasilan   = ulasilan;
S.atlanan    = atlanan;
S.atla_yolyok   = sum(ATL(:,3) == 1);
S.atla_sikisma  = sum(ATL(:,3) == 2);
S.gorev_sure = LOG(end,1);
S.yol_L      = sum(hypot(diff(LOG(:,2)), diff(LOG(:,3))));
S.tur_L      = tur_L;
S.n_plan     = size(P, 1);
S.n_kesildi  = sum(P(:,5) == 3);
S.plan_top   = sum(P(:,4));
S.plan_max   = max([P(:,4); 0]);
S.plan_ort   = mean([P(:,4); 0]);
S.rmse_ey    = sqrt(mean(LOG(iz,5).^2));
S.max_ey     = max(abs([LOG(iz,5); 0]));
S.rmse_epsi  = sqrt(mean(rad2deg(LOG(iz,6)).^2));
S.efor       = sum(LOG(:,7).^2) * dt;
S.hiza_oran  = mean(LOG(:,8) == 1);
S.hesap_ms   = 1000*mean(LOG(:,9));
S.min_aciklik = min_aciklik(ortam.G, LOG(1:10:end, 2:3), res);
% harita kalitesi: robotun dolu sandigi ama gercekte engelden 1 hucreden uzak hucreler
Gyakin = harita_sisir(ortam.G, 1.5*res, res);
S.hayalet_oran = sum(Gb(:) & ~Gyakin(:) & ~sabit(:)) / max(sum(Gb(:) & ~sabit(:)), 1);
% boyutsuz
S.ey_W       = S.rmse_ey / p.W;
S.yol_oran   = S.yol_L / tur_L;
S.sure_oran  = S.gorev_sure * p.v_max / tur_L;
S.plan_tur = plan_tur;  S.kont_tur = kont_tur;  S.arac = p.kisa;
S.yogunluk = ortam.yogunluk;  S.tohum = ortam.tohum;
if kayit
    S.log = LOG;  S.P = P;  S.Gb = Gb;  S.yollar = yollar;  S.ATL = ATL;
end
end

%% =========================================================================
function [hi, durum, plan_neden, sikisma_say, basarisiz] = sonraki_hedef(hi, nh)
sikisma_say = 0;  basarisiz = 0;
if hi >= nh
    durum = 'bitti';  plan_neden = 0;
else
    hi = hi + 1;  durum = 'devam';  plan_neden = 2;
end
end

%% =========================================================================
function Gp = ego_temizle(Gsb, Gb, X, r_sis, r_govde, res)
% Robot sisirilmis bolgenin icinde kalirsa (engelin yanindan gecerken olur)
% planlayici baslangic hucresini dolu gorur. Robot cevresi bosaltilir, ama
% gorulmus engellerin govde yaricapi kadar sisirilmis hali korunur.
Gp = Gsb;
[ny, nx] = size(Gsb);
ij = dunya2hucre(X(1:2)', res, [ny nx]);
if ~Gsb(ij(1), ij(2)), return; end
R  = ceil((r_sis + r_govde)/res) + 1;
i1 = max(1, ij(1)-R); i2 = min(ny, ij(1)+R);
j1 = max(1, ij(2)-R); j2 = min(nx, ij(2)+R);
[J, I] = meshgrid(j1:j2, i1:i2);
disk = ((I-0.5)*res - X(2)).^2 + ((J-0.5)*res - X(1)).^2 <= r_sis^2;
ham  = harita_sisir(Gb(i1:i2, j1:j2), r_govde, res);
blok = Gsb(i1:i2, j1:j2);
yeni = (blok & ~disk) | ham;
% Robotun su an durdugu yer fiziksel olarak bostur (carpisma olmadi).
% Gurultulu LiDAR noktasi robotun govde yaricapi icine dustuyse,
% robot merkezli govde diski de bosaltilir; aksi halde planlayici
% baslangic hucresini dolu gorur ve hic yol bulamaz.
ic = ij(1) - i1 + 1;  jc = ij(2) - j1 + 1;
if yeni(ic, jc)
    govde = ((I-0.5)*res - X(2)).^2 + ((J-0.5)*res - X(1)).^2 <= r_govde^2;
    yeni = yeni & ~govde;
end
Gp(i1:i2, j1:j2) = yeni;
end

%% =========================================================================
function kes = yol_kesildi(Gp, yol, ref, i_y, res)
% Robotun yol uzerindeki konumundan hedefe kadar kalan kisim hala serbest mi?
S = [0; cumsum(hypot(diff(yol(:,1)), diff(yol(:,2))))];
s_now = ref.s(min(i_y, ref.n)) * S(end) / max(ref.s(end), 1e-9);
m = find(S > s_now, 1);
kes = false;
if isempty(m), return; end
a = (s_now - S(m-1)) / max(S(m) - S(m-1), 1e-9);
p0 = yol(m-1,:) + a*(yol(m,:) - yol(m-1,:));
nokta = [p0; yol(m:end,:)];
for q = 1:size(nokta,1)-1
    if ~segment_serbest(Gp, nokta(q,:), nokta(q+1,:), res)
        kes = true; return
    end
end
end

%% =========================================================================
function c = carpisma_var(G, X, p, res)
% Arac govdesi (L x B dikdortgen) gercek haritada bir engele degiyor mu?
[u, v] = meshgrid(linspace(-p.L/2, p.L/2, 5), linspace(-p.B/2, p.B/2, 4));
cs = cos(X(3)); sn = sin(X(3));
x = X(1) + cs*u(:) - sn*v(:);
y = X(2) + sn*u(:) + cs*v(:);
[ny, nx] = size(G);
j = floor(x/res) + 1;  i = floor(y/res) + 1;
if any(i < 1 | i > ny | j < 1 | j > nx), c = true; return; end
c = any(G(i + (j-1)*ny));
end

%% =========================================================================
function d = min_aciklik(G, XY, res)
% Yorunge boyunca arac merkezinin en yakin gercek engele uzakligi [m]
[ny, nx] = size(G);
R = round(3/res);
d = inf;
for q = 1:size(XY,1)
    ij = dunya2hucre(XY(q,:), res, [ny nx]);
    i1 = max(1, ij(1)-R); i2 = min(ny, ij(1)+R);
    j1 = max(1, ij(2)-R); j2 = min(nx, ij(2)+R);
    [ii, jj] = find(G(i1:i2, j1:j2));
    if isempty(ii), continue; end
    dd = min(hypot((jj+j1-1.5)*res - XY(q,1), (ii+i1-1.5)*res - XY(q,2)));
    d = min(d, dd);
end
end
