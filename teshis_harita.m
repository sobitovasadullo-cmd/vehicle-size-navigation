%% =========================================================
%  TESHIS: BELIRLI BIR HARITADA ORTA ARACIN 4 KOMBINASYONU
%  Hangi hedefin neden atlandigini (yol yok / sikisma) gosterir.
%% =========================================================
clear; clc; close all;
kok = fileparts(mfilename('fullpath'));
addpath(fullfile(kok,'ayarlar'), fullfile(kok,'ortam'), fullfile(kok,'planlayici'), ...
        fullfile(kok,'kontrol'), fullfile(kok,'model'), fullfile(kok,'sensor'), fullfile(kok,'sim'));

YOGUNLUK = 'orta';
TOHUM    = 101;          % sorunlu harita
ARAC     = 'orta';

s = senaryo_ayar(YOGUNLUK);
ortam = ortam_olustur(s, TOHUM);
p = arac_parametreleri(ARAC);
A = ortam_erisim_analizi(ortam, s, {'kucuk','orta'});
fprintf('Gercek haritada %s arac icin erisilebilir hedef: %d/8\n\n', ARAC, A(2).hedef_erisim);

planlar = {'rrtstar','dstarlite'};  kontlar = {'purepursuit','mpc'};
figure('Position',[40 40 1300 1100],'Color','w');
for i = 1:2
    for j = 1:2
        S = tek_kosu(ortam, s, p, planlar{i}, kontlar{j}, TOHUM, true);
        fprintf('%-10s %-12s | %-8s | ulasilan %d | atlanan %d (yol yok %d, sikisma %d)\n', ...
            planlar{i}, kontlar{j}, S.durum, S.ulasilan, S.atlanan, S.atla_yolyok, S.atla_sikisma);
        for q = 1:size(S.ATL,1)
            neden = {'yol yok','sikisma'};
            fprintf('      t=%5.0f s  H%d atlandi (%s), robot konumu (%.1f, %.1f)\n', ...
                S.ATL(q,1), S.ATL(q,2), neden{S.ATL(q,3)}, S.ATL(q,4), S.ATL(q,5));
        end
        subplot(2,2,(i-1)*2+j); hold on
        [ii,jj] = find(ortam.G); plot((jj-0.5)*s.res,(ii-0.5)*s.res,'.','Color',[0.82 0.80 0.76],'MarkerSize',2);
        [ii,jj] = find(S.Gb);    plot((jj-0.5)*s.res,(ii-0.5)*s.res,'.','Color',[0.25 0.20 0.15],'MarkerSize',3);
        plot(S.log(:,2), S.log(:,3), 'b-', 'LineWidth', 1.3);
        plot(ortam.hedefler(:,1), ortam.hedefler(:,2), 'p', 'MarkerSize', 11, 'MarkerFaceColor','r','MarkerEdgeColor','k');
        for h = 1:8, text(ortam.hedefler(h,1)+0.8, ortam.hedefler(h,2)+0.8, sprintf('H%d',h), 'FontWeight','bold'); end
        if ~isempty(S.ATL), plot(S.ATL(:,4), S.ATL(:,5), 'mx', 'MarkerSize', 14, 'LineWidth', 3); end
        axis equal; axis([0 50 0 50]); box on
        title(sprintf('%s + %s | %s | %d/8', planlar{i}, kontlar{j}, S.durum, S.ulasilan), 'FontSize', 9);
    end
end
fprintf('\nMor X: hedefin atlandigi an robotun bulundugu yer\n');
