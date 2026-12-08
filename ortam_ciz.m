function ortam_ciz(ortam, s, A)
%ORTAM_CIZ  Haritayi, hedefleri ve (verilirse) arac erisim farkini cizer
%   ortam_ciz(ortam, s)        -> yalnizca harita
%   ortam_ciz(ortam, s, A)     -> A = ortam_erisim_analizi(...) ciktisi;
%                                 kucuk aracin erisip orta aracin erisemedigi
%                                 bolgeler turuncu gosterilir (dar gecitler)

hold on
% Zemin
fill([0 s.alan_x s.alan_x 0], [0 0 s.alan_y s.alan_y], [0.92 0.94 0.84], 'EdgeColor','none');

% Erisim farki (kucuk erisir, orta erisemez)
if nargin >= 3 && numel(A) >= 2
    fark = A(1).R & ~A(2).R & ~ortam.G;
    [ii, jj] = find(fark);
    if ~isempty(ii)
        plot((jj-0.5)*s.res, (ii-0.5)*s.res, 's', 'MarkerSize', 1.5, ...
            'MarkerFaceColor', [1.0 0.65 0.2], 'MarkerEdgeColor', 'none');
    end
end

% Engeller (vektorel cizim)
th = linspace(0, 2*pi, 40);
for k = 1:size(ortam.engeller,1)
    e = ortam.engeller(k,:);
    if e(1) == 1
        fill(e(2)+e(4)*cos(th), e(3)+e(4)*sin(th), [0.45 0.32 0.20], 'EdgeColor',[0.2 0.15 0.1]);
    else
        a = e(4); b = e(5); t = e(6);
        K = [-a -b; a -b; a b; -a b]';
        Rm = [cos(t) -sin(t); sin(t) cos(t)];
        P = Rm*K;
        fill(e(2)+P(1,:), e(3)+P(2,:), [0.35 0.35 0.40], 'EdgeColor',[0.15 0.15 0.2]);
    end
end

% Gorev turu (yalnizca sira; gercek yol degil)
tur = [ortam.baslangic; ortam.hedefler];
plot(tur(:,1), tur(:,2), ':', 'Color', [0.2 0.3 0.8], 'LineWidth', 1);

% Hedefler ve baslangic
plot(ortam.hedefler(:,1), ortam.hedefler(:,2), 'p', 'MarkerSize', 13, ...
    'MarkerFaceColor', [0.9 0.15 0.15], 'MarkerEdgeColor', 'k');
for k = 1:size(ortam.hedefler,1)
    text(ortam.hedefler(k,1)+0.8, ortam.hedefler(k,2)+0.8, sprintf('H%d',k), ...
        'FontWeight','bold','FontSize',8);
end
plot(ortam.baslangic(1), ortam.baslangic(2), 'o', 'MarkerSize', 10, ...
    'MarkerFaceColor', [0.1 0.7 0.2], 'MarkerEdgeColor', 'k');
% Arac baslangic konumunda (kucuk arac; 4x buyutulmus cizim)
arac_ciz(ortam.baslangic(1), ortam.baslangic(2), ortam.bas_psi, arac_parametreleri('kucuk'));
text(ortam.baslangic(1)+1.2, ortam.baslangic(2)-0.2, 'Arac (baslangic)', ...
    'FontWeight','bold','FontSize',8,'Color',[0 0.45 0]);

rectangle('Position', [0 0 s.alan_x s.alan_y], 'EdgeColor', 'k', 'LineWidth', 2);
axis equal; axis([-1 s.alan_x+1 -1 s.alan_y+1]); box on; grid on
xlabel('X [m]'); ylabel('Y [m]');
title(sprintf('Yogunluk: %s | doluluk %%%.1f | %d engel | tohum %d', ...
    ortam.yogunluk, 100*ortam.doluluk, size(ortam.engeller,1), ortam.tohum), ...
    'FontSize', 9);
end
