%% =========================================================
%  ASAMA 1 TESTI: ARAC PARAMETRELERI + 50x50 m ORTAM URETECI
%  Uc yogunluk seviyesi icin harita uretir, iki arac sinifi icin
%  erisilebilirligi olcer ve haritalari cizer.
%% =========================================================
clear; clc; close all;
kok = fileparts(mfilename('fullpath'));
addpath(fullfile(kok,'ayarlar'), fullfile(kok,'ortam'));

%% ---- 1. Arac parametreleri ----
siniflar = {'kucuk','orta'};
fprintf('=== ARAC PARAMETRELERI ===\n');
fprintf('%-26s | %8s | %8s | %8s | %8s | %8s | %8s\n', ...
    'Arac','L [m]','W [m]','v_max','w_max','tau [s]','r_govde');
for k = 1:2
    p = arac_parametreleri(siniflar{k});
    fprintf('%-26s | %8.3f | %8.3f | %8.3f | %8.3f | %8.2f | %8.3f\n', ...
        p.isim, p.L, p.W, p.v_max, p.omega_max, p.tau, p.r_govde);
end

%% ---- 2. Uc yogunlukta harita ----
yogunluklar = {'dusuk','orta','yuksek'};
tohum = 1;
fprintf('\n=== ORTAMLAR (tohum %d) ===\n', tohum);
fprintf('%-7s | %7s | %6s | %5s | %16s | %16s | %6s\n', 'Yogunl.', 'Doluluk', 'Engel', ...
    'Den.', 'Kucuk: alan/hedef', 'Orta: alan/hedef', 'Sure');

figure('Name','Asama 1 - Ortamlar','Position',[40 60 1500 520], 'Color','w');
for y = 1:3
    s = senaryo_ayar(yogunluklar{y});
    tic;
    ortam = ortam_olustur(s, tohum);
    A = ortam_erisim_analizi(ortam, s, siniflar);
    t_gecen = toc;
    fprintf('%-7s | %6.1f%% | %6d | %5d | %8.1f%% %3d/%d | %8.1f%% %3d/%d | %5.2fs\n', ...
        yogunluklar{y}, 100*ortam.doluluk, size(ortam.engeller,1), ortam.deneme, ...
        100*A(1).serbest_oran, A(1).hedef_erisim, A(1).hedef_toplam, ...
        100*A(2).serbest_oran, A(2).hedef_erisim, A(2).hedef_toplam, t_gecen);

    subplot(1,3,y);
    ortam_ciz(ortam, s, A);
end
annotation('textbox',[0.3 0.01 0.4 0.04],'String', ...
    'Turuncu: kucuk aracin girebildigi, orta aracin giremedigi alan', ...
    'EdgeColor','none','HorizontalAlignment','center','FontSize',9);

%% ---- 3. Tekrarlanabilirlik kontrolu ----
s = senaryo_ayar('orta');
o1 = ortam_olustur(s, 5);  o2 = ortam_olustur(s, 5);  o3 = ortam_olustur(s, 6);
fprintf('\nAyni tohum ayni harita mi?   %d (beklenen 1)\n', isequal(o1.G, o2.G) && isequal(o1.hedefler, o2.hedefler));
fprintf('Farkli tohum farkli harita mi? %d (beklenen 1)\n', ~isequal(o1.G, o3.G));

saveas(gcf, fullfile(kok, 'asama1_ortamlar.png'));
fprintf('\nasama1_ortamlar.png kaydedildi.\n');
