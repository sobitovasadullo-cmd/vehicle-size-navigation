%% =========================================================
%  ASAMA 5: TOPLU DENEY
%  2 planlayici x 2 kontrolcu x 2 arac x 3 yogunluk x 30 harita = 720 kosu
%
%  - Yarida kesilirse (Ctrl+C, elektrik vb.) ayni dosyayi tekrar calistirin;
%    biten haritalar atlanir, kaldigi yerden devam eder.
%  - Once DENEME = true ile kisa bir deneme yapin (2 harita, 32 kosu).
%  - Parallel Computing Toolbox varsa once  parpool  ile havuz acin;
%    yoksa kosular sirayla calisir (sonuc ayni, sure daha uzun).
%% =========================================================
clear; clc;
kok = fileparts(mfilename('fullpath'));
if ~exist(fullfile(kok,'ayarlar'), 'dir')   % kaydedilmemis kopya gecici klasorden calistiysa
    kok = pwd;
end
if ~exist(fullfile(kok,'ayarlar'), 'dir')
    error('Proje klasoru bulunamadi. Once dosyayi kaydedin (Ctrl+S) ve "cd D:\\proje" yazin.');
end
addpath(fullfile(kok,'ayarlar'), fullfile(kok,'ortam'), fullfile(kok,'planlayici'), ...
        fullfile(kok,'kontrol'), fullfile(kok,'model'), fullfile(kok,'sensor'), fullfile(kok,'sim'));
if ~exist(fullfile(kok,'sonuclar'), 'dir'), mkdir(fullfile(kok,'sonuclar')); end

DENEME = true;      % <-- asil deney icin false yapin

d.araclar = {'kucuk','orta'};
d.planlar = {'rrtstar','dstarlite'};
d.kontlar = {'purepursuit','mpc'};
if DENEME
    d.yogunluklar = {'orta'};
    d.tohumlar    = 101:102;          % asil deneyde kullanilmayan tohumlar
    d.dosya       = fullfile(kok, 'sonuclar', 'deneme_sonuclari.mat');
else
    d.yogunluklar = {'dusuk','orta','yuksek'};
    d.tohumlar    = 1:30;
    d.dosya       = fullfile(kok, 'sonuclar', 'deney_sonuclari.mat');
end

R = toplu_deney(d);

%% ---- Hizli ozet (ortanca degerler) ----
fprintf('\nBasari*: arac icin ulasilabilir tum hedeflere carpismadan ulasma orani\n');
fprintf('Yol/tur ve Sure: yalnizca Basari* olan kosularin ortancasi\n');
fprintf('\n%-6s %-10s %-12s | %7s | %7s | %7s | %7s | %6s | %7s | %7s\n', 'Arac','Planlayici','Kontrolcu', ...
    'Basari*','Carpis.','Yol/tur','Sure[s]','ey/W','Plan[s]','Hayalet');
for a = d.araclar
    for i = d.planlar
        for j = d.kontlar
            m = strcmp({R.arac}, a{1}) & strcmp({R.plan_tur}, i{1}) & strcmp({R.kont_tur}, j{1});
            if ~any(m), continue; end
            b = m & [R.basari_erisilebilir];
            fprintf('%-6s %-10s %-12s | %6.0f%% | %7d | %7.3f | %7.0f | %6.3f | %7.2f | %7.3f\n', a{1}, i{1}, j{1}, ...
                100*mean([R(m).basari_erisilebilir]), sum([R(m).carpisma]), median([R(b).yol_oran]), ...
                median([R(b).gorev_sure]), median([R(m).ey_W]), median([R(m).plan_top]), median([R(m).hayalet_oran]));
        end
    end
end
