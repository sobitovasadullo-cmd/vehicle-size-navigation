function p = arac_parametreleri(sinif)
%ARAC_PARAMETRELERI  Arac siniflarinin fiziksel parametreleri
%   p = arac_parametreleri('kucuk')  -> Tezdeki ticari 4WD robot (0.255 m)
%   p = arac_parametreleri('orta')   -> Clearpath Husky A200 sinifi (0.99 m)
%
%   Her iki arac da ayni model yapisini kullanir:
%   diferansiyel surus + birinci dereceden motor gecikmesi (arac_dinamigi_4x4).
%   Kaynak alanlari (p.kaynak) hangi degerin uretici verisi, hangisinin
%   hesaplanan, hangisinin kabul oldugunu gosterir.

if nargin < 1, sinif = 'kucuk'; end

switch lower(sinif)

    case 'kucuk'
        % ---- Tezdeki gercek robot (Cizelge 3.1) ----
        p.isim  = 'Kucuk (4WD, 0.255 m)';
        p.kisa  = 'kucuk';
        p.m     = 1.0;      % [kg]  kabul
        p.L     = 0.255;    % [m]   sasi boyu (uretici)
        p.B     = 0.204;    % [m]   toplam genislik: 15 cm sasi + 2x2.7 cm tekerlek (kabul)
        p.W     = 0.170;    % [m]   etkin iz genisligi (kabul)
        p.rw    = 0.0325;   % [m]   tekerlek yaricapi (uretici, 6.5 cm cap)
        p.motor_rpm = 250;  % [RPM] uretici
        v_teorik    = p.motor_rpm*2*pi/60 * p.rw;   % 0.851 m/s
        p.v_max = 0.65 * v_teorik;                  % 0.553 m/s (%65 kullanim katsayisi)
        p.tau   = 0.3;      % [s]   motor zaman sabiti (kabul)
        % Prototipte LiDAR ile olculen degerler (bilgi amacli, modelde kullanilmaz)
        p.olculen.v_seyir   = 0.816;   % [m/s] ortalama seyir hizi
        p.olculen.w_yerinde = deg2rad([308.3 328.1]); % [rad/s] sol/sag yerinde donus
        p.olculen.kayma     = 0.03;    % [m] donuste ortanca yanal kayma
        p.kaynak = 'L, rw, rpm: uretici | v_max, w_max: hesaplanan | m, W, B, tau: kabul';

    case 'orta'
        % ---- Clearpath Husky A200 (uretici kilavuzu ve veri sayfasi) ----
        p.isim  = 'Orta (Husky A200, 0.99 m)';
        p.kisa  = 'orta';
        p.m     = 50;       % [kg]  uretici
        p.L     = 0.990;    % [m]   uretici
        p.B     = 0.670;    % [m]   uretici (toplam genislik)
        p.W     = 0.555;    % [m]   etkin iz genisligi (uretici kilavuzu)
        p.rw    = 0.165;    % [m]   330 mm tekerlek capi (uretici)
        p.motor_rpm = NaN;  % uretici RPM vermiyor; hiz dogrudan verilmis
        p.v_max = 1.0;      % [m/s] uretici azami hiz
        p.tau   = 0.5;      % [s]   motor zaman sabiti (kabul: 50x kutle -> daha yavas tepki)
        p.olculen = struct();
        p.kaynak = 'L, B, W, rw, m, v_max: uretici | w_max: hesaplanan | tau: kabul';

    otherwise
        error('Bilinmeyen arac sinifi: %s (kucuk | orta)', sinif);
end

% ---- Turetilen buyuklukler (her iki sinif icin ayni formul) ----
p.omega_max = 2*p.v_max / p.W;                 % [rad/s] kinematik ust sinir
p.J         = (1/12)*p.m*(p.L^2 + p.B^2);      % [kg m^2] yaw eylemsizlik momenti
p.r_govde   = 0.5*sqrt(p.L^2 + p.B^2);         % [m] govdeyi cevreleyen daire yaricapi
                                               %     (yerinde donuste supurulen alan)
% Gorsellestirme buyutmesi: kucuk arac 50x50 m haritada gorunsun diye.
% Hicbir hesaba girmez.
if strcmp(p.kisa,'kucuk'), p.gorsel_olcek = 4; else, p.gorsel_olcek = 1.5; end
end
