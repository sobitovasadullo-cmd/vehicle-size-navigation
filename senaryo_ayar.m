function s = senaryo_ayar(yogunluk)
%SENARYO_AYAR  50x50 m acik tarla senaryosunun ayarlari
%   s = senaryo_ayar('dusuk' | 'orta' | 'yuksek')
%   Yogunluk, engellerin kapladigi alan oranini belirler.

if nargin < 1, yogunluk = 'orta'; end

% ---- Alan ve izgara ----
s.alan_x   = 50;        % [m]
s.alan_y   = 50;        % [m]
s.res      = 0.10;      % [m] izgara cozunurlugu -> 500 x 500 hucre
s.kenar    = 1.0;       % [m] sinir boyunca engel/hedef konmayan serit

% ---- Engel yogunlugu (alanin dolu orani) ----
switch lower(yogunluk)
    case 'dusuk',  s.doluluk = 0.05;
    case 'orta',   s.doluluk = 0.10;
    case 'yuksek', s.doluluk = 0.15;
    otherwise, error('Yogunluk: dusuk | orta | yuksek');
end
s.yogunluk = lower(yogunluk);

% ---- Engel tipleri ----
% Daire: tas, agac govdesi, direk     -> yaricap araligi
% Dikdortgen: ekipman, saman balyasi  -> boyut araliklari, rastgele aci
s.daire_orani  = 0.55;          % engellerin yaklasik %55'i daire
s.daire_r      = [0.30 1.20];   % [m]
s.dikd_uzun    = [1.00 4.00];   % [m]
s.dikd_kisa    = [0.50 1.50];   % [m]
s.engel_arasi_min = 0.0;        % [m] 0: engeller degebilir/ust uste binebilir

% ---- Baslangic ve hedefler ----
s.baslangic    = [2.5, 2.5];    % [m]
s.bas_psi      = pi/4;          % [rad]
s.bas_bos_r    = 3.0;           % [m] baslangic cevresi engelsiz
s.n_hedef      = 8;             % ziyaret edilecek hedef (ot kumesi) sayisi
s.hedef_arasi_min = 10.0;       % [m] hedefler arasi en kucuk mesafe
s.hedef_engel_min = 1.0;        % [m] hedef ile engel arasi en kucuk mesafe

% ---- Erisilebilirlik garantisi ----
% Haritalar KUCUK arac icin erisilebilir uretilir. Orta aracin hedeflere
% ulasip ulasamamasi bir bulgudur (dar gecit etkisi).
s.referans_arac = 'kucuk';
s.guvenlik_payi = 0.15;         % [m] govde yaricapina eklenen pay (her iki arac icin ayni)

% ---- Sensor (her iki arac icin ayni) ----
% YDLidar X2: 360 derece, 0.12-8 m (prototipte kullanilan sensor)
s.lidar.menzil   = 8.0;         % [m]
s.lidar.min      = 0.12;        % [m]
s.lidar.n_isin   = 360;
s.lidar.gurultu  = 0.01;        % [m] 1-sigma
s.lidar.aralik   = 0.2;         % [m] her 0.2 m ilerlemede bir tarama

% ---- Simulasyon ----
s.dt = 0.05;                    % [s] RK4 adimi (tezle ayni)
end
