%% =========================================================
%  ASAMA 2 TESTI: RRT* ve D* LITE (STATIK HARITA)
%  - Iki planlayici ayni haritada baslangic -> H1 -> ... -> H8 gorevini planlar
%  - Harita tamamen biliniyor (statik test). LiDAR ile kesif Asama 4'te.
%  - RRT*'in rastgeleligi 5 farkli tohumla olculur
%  - D* Lite'in artimli guncellemesi sifirdan planlamayla karsilastirilir
%% =========================================================
clear; clc; close all;
kok = fileparts(mfilename('fullpath'));
addpath(fullfile(kok,'ayarlar'), fullfile(kok,'ortam'), fullfile(kok,'planlayici'), fullfile(kok,'testler'));

%% ---- 1. Ortam ve arac ----
s = senaryo_ayar('orta');
ortam = ortam_olustur(s, 1);
p = arac_parametreleri('kucuk');
Gs = harita_sisir(ortam.G, p.r_govde + s.guvenlik_payi, s.res);
noktalar = [ortam.baslangic; ortam.hedefler];
n_bacak = size(noktalar,1) - 1;
fprintf('Harita: %s yogunluk, %d engel, arac: %s\n\n', s.yogunluk, size(ortam.engeller,1), p.isim);

%% ---- 2. Her iki planlayici ile tum gorev ----
turler = {'rrtstar','dstarlite'};
isimler = {'RRT*','D* Lite'};
sonuc = struct();
for t = 1:2
    a = planlayici_ayar(turler{t});
    rng(1);
    yollar = cell(n_bacak,1);
    S = zeros(n_bacak, 4);    % [sure, uzunluk, uzunluk_ham, is_yuku]
    for k = 1:n_bacak
        [yol, b] = planla(a, [], Gs, noktalar(k,:), noktalar(k+1,:), s.res);
        if ~b.basari, warning('%s: bacak %d bulunamadi', isimler{t}, k); end
        yollar{k} = yol;
        S(k,:) = [b.sure, b.uzunluk, b.uzunluk_ham, b.is_yuku];
    end
    sonuc(t).yollar = yollar;  sonuc(t).S = S;
    fprintf('%-8s | toplam yol %6.1f m (ham %6.1f m) | toplam sure %6.2f s | en uzun bacak suresi %5.2f s\n', ...
        isimler{t}, sum(S(:,2)), sum(S(:,3)), sum(S(:,1)), max(S(:,1)));
end

%% ---- 3. Bacak bazinda tablo ----
fprintf('\n%-6s | %18s | %18s\n', 'Bacak', 'RRT* [m] / [s]', 'D* Lite [m] / [s]');
for k = 1:n_bacak
    fprintf('%-6s | %8.1f / %7.2f | %8.1f / %7.2f\n', sprintf('%d->%d',k-1,k), ...
        sonuc(1).S(k,2), sonuc(1).S(k,1), sonuc(2).S(k,2), sonuc(2).S(k,1));
end

%% ---- 4. RRT* rastgeleligi: ayni bacak, 5 tohum ----
a = planlayici_ayar('rrtstar');
k_test = 2;   % H1 -> H2
L = zeros(5,1);
for tohum = 1:5
    rng(tohum);
    [~, b] = planla(a, [], Gs, noktalar(k_test,:), noktalar(k_test+1,:), s.res);
    L(tohum) = b.uzunluk;
end
[~, bd] = planla(planlayici_ayar('dstarlite'), [], Gs, noktalar(k_test,:), noktalar(k_test+1,:), s.res);
fprintf('\nRRT* tekrarlanabilirlik (H1->H2, 5 tohum): %.2f +/- %.2f m (min %.2f, max %.2f)\n', ...
    mean(L), std(L), min(L), max(L));
fprintf('D* Lite ayni bacak (deterministik)       : %.2f m\n', bd.uzunluk);

%% ---- 5. D* Lite artimli guncelleme ----
% H1 -> H2 planlanir; robot yolun 1/4'une ilerlerken yolun ortasina
% yeni bir engel (1.2 m kare) "kesfedilir".
a = planlayici_ayar('dstarlite');
[yol0, b0, durum] = planla(a, [], Gs, noktalar(k_test,:), noktalar(k_test+1,:), s.res);
% yol uzerinde yay uzunluguna gore %25 (robot) ve %55 (yeni engel) noktalari
sy = [0; cumsum(hypot(diff(yol0(:,1)), diff(yol0(:,2))))];
robot = [interp1(sy, yol0(:,1), 0.25*sy(end)), interp1(sy, yol0(:,2), 0.25*sy(end))];
orta  = [interp1(sy, yol0(:,1), 0.55*sy(end)), interp1(sy, yol0(:,2), 0.55*sy(end))];
G2 = ortam.G;
e_yeni = [2, orta(1), orta(2), 0.6, 0.6, 0];
G2 = engel_rasterle(G2, e_yeni, s.res);
Gs2 = harita_sisir(G2, p.r_govde + s.guvenlik_payi, s.res);
[yol1, b1] = planla(a, durum, Gs2, robot, noktalar(k_test+1,:), s.res);   % artimli
[~, b2]    = planla(a, [],    Gs2, robot, noktalar(k_test+1,:), s.res);   % sifirdan
fprintf('\nD* Lite yeni engel sonrasi:\n');
fprintf('  artimli : %6d dugum, %.3f s, maliyet %.2f m\n', b1.is_yuku, b1.sure, b1.maliyet);
fprintf('  sifirdan: %6d dugum, %.3f s, maliyet %.2f m\n', b2.is_yuku, b2.sure, b2.maliyet);
fprintf('  ayni maliyet mi? %d (beklenen 1)\n', abs(b1.maliyet - b2.maliyet) < 1e-6);

%% ---- 6. Cizim ----
figure('Name','Asama 2 - Planlayicilar','Position',[40 60 1400 650],'Color','w');
renk = {[0.85 0.2 0.1], [0.1 0.35 0.85]};
for t = 1:2
    subplot(1,2,t);
    ortam_ciz(ortam, s);
    for k = 1:n_bacak
        y = sonuc(t).yollar{k};
        if ~isempty(y), plot(y(:,1), y(:,2), '-', 'Color', renk{t}, 'LineWidth', 2); end
    end
    title(sprintf('%s | toplam %.1f m | %.1f s', isimler{t}, sum(sonuc(t).S(:,2)), ...
        sum(sonuc(t).S(:,1))), 'FontSize', 10);
end
saveas(gcf, fullfile(kok, 'asama2_planlayicilar.png'));

figure('Name','Asama 2 - D* Lite artimli','Position',[80 80 650 650],'Color','w');
ortam_ciz(ortam, s);
fill(orta(1)+0.6*[-1 1 1 -1], orta(2)+0.6*[-1 -1 1 1], [0.9 0.1 0.6]);
plot(yol0(:,1), yol0(:,2), '--', 'Color', [0.5 0.5 0.5], 'LineWidth', 1.5);
plot(yol1(:,1), yol1(:,2), '-', 'Color', [0.1 0.35 0.85], 'LineWidth', 2);
plot(robot(1), robot(2), 'ko', 'MarkerFaceColor', 'y', 'MarkerSize', 9);
xlim([min([yol0(:,1);yol1(:,1)])-4, max([yol0(:,1);yol1(:,1)])+4]);
ylim([min([yol0(:,2);yol1(:,2)])-4, max([yol0(:,2);yol1(:,2)])+4]);
title(sprintf('D* Lite: yeni engel (pembe) -> artimli yeniden plan (%d dugum)', b1.is_yuku), 'FontSize', 10);
saveas(gcf, fullfile(kok, 'asama2_dstar_artimli.png'));
fprintf('\nasama2_planlayicilar.png ve asama2_dstar_artimli.png kaydedildi.\n');
