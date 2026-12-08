%% =========================================================
%  ASAMA 4 TESTI: TAM GOREV SIMULASYONU (BILINMEYEN HARITA)
%  - Robot haritayi bilmeden baslar, LiDAR ile engelleri kesfeder
%  - Yol kesildiginde yeniden planlar (her iki planlayici icin ayni kural)
%  - 2 planlayici x 2 kontrolcu x 2 arac = 8 kosu, ayni harita (orta, tohum 1)
%% =========================================================
clear; clc; close all;
kok = fileparts(mfilename('fullpath'));
addpath(fullfile(kok,'ayarlar'), fullfile(kok,'ortam'), fullfile(kok,'planlayici'), ...
        fullfile(kok,'kontrol'), fullfile(kok,'model'), fullfile(kok,'sensor'), fullfile(kok,'sim'));

s = senaryo_ayar('orta');
ortam = ortam_olustur(s, 1);
planlar  = {'rrtstar','dstarlite'};   p_isim = {'RRT*','D* Lite'};
kontlar  = {'purepursuit','mpc'};     k_isim = {'PP','MPC'};
siniflar = {'kucuk','orta'};

fprintf('%-6s | %-12s | %-8s | %3s | %6s | %6s | %6s | %5s | %7s | %6s | %6s | %5s | %6s\n', ...
    'Arac','Kombinasyon','Durum','Hdf','Sure','Yol','Yol/tur','Plan','Plan[s]','ey/W','MAXey','Efor','Aciklk');
SON = cell(2,2,2);
for a = 1:2
    p = arac_parametreleri(siniflar{a});
    for i = 1:2
        for j = 1:2
            tic;
            S = tek_kosu(ortam, s, p, planlar{i}, kontlar{j}, 1, true);
            SON{a,i,j} = S;
            fprintf('%-6s | %-12s | %-8s | %d/8 | %5.0fs | %5.1fm | %6.3f | %5d | %7.2f | %6.3f | %5.3fm | %5.1f | %5.2fm   (%.0f s)\n', ...
                p.kisa, [p_isim{i} '+' k_isim{j}], S.durum, S.ulasilan, S.gorev_sure, S.yol_L, ...
                S.yol_oran, S.n_plan, S.plan_top, S.ey_W, S.max_ey, S.efor, S.min_aciklik, toc);
        end
    end
end

%% ---- Cizim: her arac icin 4 kombinasyon ----
renk = {[0.85 0.33 0.10], [0.0 0.45 0.74]};
for a = 1:2
    p = arac_parametreleri(siniflar{a});
    figure('Name',sprintf('Asama 4 - %s',p.isim),'Position',[40 40 1300 1100],'Color','w');
    for i = 1:2
        for j = 1:2
            S = SON{a,i,j};
            subplot(2,2,(i-1)*2+j); hold on
            fill([0 50 50 0],[0 0 50 50],[0.95 0.96 0.90],'EdgeColor','none');
            % gercek engeller (soluk) ve robotun gordugu hucreler (koyu)
            [ii,jj] = find(ortam.G);   plot((jj-0.5)*s.res,(ii-0.5)*s.res,'.','Color',[0.82 0.80 0.76],'MarkerSize',2);
            [ii,jj] = find(S.Gb);      plot((jj-0.5)*s.res,(ii-0.5)*s.res,'.','Color',[0.25 0.20 0.15],'MarkerSize',3);
            plot(S.log(:,2), S.log(:,3), '-', 'Color', renk{i}, 'LineWidth', 1.5);
            kes = S.P(:,5) == 3;
            plot(S.P(kes,2), S.P(kes,3), 'k^', 'MarkerSize', 5, 'MarkerFaceColor', 'y');
            plot(ortam.hedefler(:,1), ortam.hedefler(:,2), 'p', 'MarkerSize', 11, 'MarkerFaceColor',[0.9 0.15 0.15],'MarkerEdgeColor','k');
            plot(ortam.baslangic(1), ortam.baslangic(2), 'o', 'MarkerSize', 9, 'MarkerFaceColor',[0.1 0.7 0.2],'MarkerEdgeColor','k');
            axis equal; axis([0 50 0 50]); box on
            title(sprintf('%s + %s | %s | %.0f s | %.1f m | %d yeniden plan', p_isim{i}, k_isim{j}, ...
                S.durum, S.gorev_sure, S.yol_L, S.n_kesildi), 'FontSize', 9);
        end
    end
    saveas(gcf, fullfile(kok, sprintf('asama4_%s.png', p.kisa)));
end
fprintf('\nasama4_kucuk.png ve asama4_orta.png kaydedildi.\n');
fprintf('Koyu noktalar: robotun LiDAR ile gordugu engeller | sari ucgen: yol kesildi, yeniden plan\n');
