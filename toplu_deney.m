function R = toplu_deney(d)
%TOPLU_DENEY  Tum kombinasyonlari cok sayida haritada calistirir
%   R = toplu_deney(d)   d alanlari (bkz. calistir_deney.m):
%     yogunluklar, tohumlar, araclar, planlar, kontlar, dosya
%   - Her (yogunluk, tohum) icin harita bir kez uretilir; 16 kosu
%     (2 arac x 2 planlayici x 2 kontrolcu) ayni haritayi kullanir.
%   - Her harita bittiginde sonuclar diske yazilir. Deney yarida
%     kesilirse ayni komut kaldigi yerden devam eder.
%   - parfor: Parallel Computing Toolbox varsa paralel, yoksa sirali calisir.

if exist(d.dosya, 'file')
    yuk = load(d.dosya, 'R');  R = yuk.R;
    fprintf('Onceki sonuclar yuklendi: %d kosu.\n', numel(R));
else
    R = struct([]);
end
bitti = anahtar_listesi(R);

kombo = {};
for a = 1:numel(d.araclar)
    for i = 1:numel(d.planlar)
        for j = 1:numel(d.kontlar)
            kombo(end+1, :) = {d.araclar{a}, d.planlar{i}, d.kontlar{j}}; %#ok<AGROW>
        end
    end
end
nk = size(kombo, 1);
toplam = numel(d.yogunluklar) * numel(d.tohumlar) * nk;
t_bas = tic;  yapilan = 0;

for y = 1:numel(d.yogunluklar)
    s = senaryo_ayar(d.yogunluklar{y});
    for tohum = d.tohumlar
        % bu haritanin eksik kosulari
        eksik = false(nk, 1);
        for q = 1:nk
            eksik(q) = ~any(strcmp(bitti, anahtar(s.yogunluk, tohum, kombo{q,:})));
        end
        if ~any(eksik), continue; end
        ortam = ortam_olustur(s, tohum);
        A = ortam_erisim_analizi(ortam, s, d.araclar);
        idx = find(eksik);
        parca = cell(numel(idx), 1);
        parfor q = 1:numel(idx)
            kq = kombo(idx(q), :);
            p  = arac_parametreleri(kq{1});
            t0 = tic;
            S  = tek_kosu(ortam, s, p, kq{2}, kq{3}, tohum, false);
            S.duvar_s = toc(t0);
            parca{q} = S;
        end
        for q = 1:numel(idx)
            S = parca{q};
            ka = find(strcmp(d.araclar, S.arac));
            S.harita_serbest = A(ka).serbest_oran;      % aracin erisebildigi bos alan orani
            S.harita_doluluk = ortam.doluluk;
            S.harita_hedef_erisim = A(ka).hedef_erisim; % gercek haritada bu arac icin ulasilabilir hedef
            % Asil basari olcutu: carpismadan, bu arac icin ulasilabilir TUM hedeflere ulasti mi?
            S.basari_erisilebilir = ~S.carpisma && S.ulasilan >= S.harita_hedef_erisim;
            S.anahtar = anahtar(s.yogunluk, tohum, S.arac, S.plan_tur, S.kont_tur);
            if isempty(R), R = S; else, R(end+1) = S; end %#ok<AGROW>
        end
        bitti = anahtar_listesi(R);
        save(d.dosya, 'R');
        yapilan = yapilan + numel(idx);
        gecen = toc(t_bas);
        kalan_kosu = toplam - numel(R);
        fprintf('[%s] %-6s tohum %2d bitti | toplam %d/%d | bu oturumda %.1f dk | tahmini kalan %.1f dk\n', ...
            datestr(now, 'HH:MM'), s.yogunluk, tohum, numel(R), toplam, gecen/60, ...
            gecen/max(yapilan,1)*kalan_kosu/60);
    end
end
csv_yaz(R, strrep(d.dosya, '.mat', '.csv'));
fprintf('Deney tamamlandi: %d kosu. Sonuclar: %s\n', numel(R), d.dosya);
end

%% -------------------------------------------------------------------------
function k = anahtar(yog, tohum, arac, plan, kont)
k = sprintf('%s|%d|%s|%s|%s', yog, tohum, arac, plan, kont);
end

function L = anahtar_listesi(R)
if isempty(R), L = {}; else, L = {R.anahtar}; end
end

function csv_yaz(R, dosya)
% MATLAB ve Octave'da ayni calissin diye elle yazilir (writetable gerekmez)
alan = {'yogunluk','tohum','arac','plan_tur','kont_tur','durum','basari','carpisma', ...
        'ulasilan','atlanan','gorev_sure','yol_L','tur_L','yol_oran','sure_oran', ...
        'n_plan','n_kesildi','plan_top','plan_max','plan_ort','rmse_ey','max_ey','ey_W', ...
        'rmse_epsi','efor','hiza_oran','hesap_ms','min_aciklik','harita_serbest', ...
        'harita_doluluk','harita_hedef_erisim','basari_erisilebilir','atla_yolyok', ...
        'atla_sikisma','hayalet_oran','duvar_s'};
f = fopen(dosya, 'w');
fprintf(f, '%s\n', strjoin(alan, ','));
for r = 1:numel(R)
    hucre = cell(1, numel(alan));
    for a = 1:numel(alan)
        v = R(r).(alan{a});
        if ischar(v), hucre{a} = v;
        elseif islogical(v), hucre{a} = sprintf('%d', v);
        else, hucre{a} = sprintf('%.6g', v);
        end
    end
    fprintf(f, '%s\n', strjoin(hucre, ','));
end
fclose(f);
end
