function [yol, bilgi, durum] = planla(a, durum, Gs, bas, hedef, res)
%PLANLA  Iki planlayici icin ortak arayuz
%   [yol, bilgi, durum] = planla(a, durum, Gs, bas, hedef, res)
%   a     : planlayici_ayar('rrtstar' | 'dstarlite')
%   durum : planlayicinin ic durumu ([] ile baslayin; her cagridan sonra geri verin)
%           RRT*  : kullanilmaz (her sorgu sifirdan)
%           D* Lite: arama agaci saklanir; hedef ayni kaldikca artimli guncellenir
%   Gs    : su anki (bilinen) sisirilmis harita
%   yol   : [n x 2] [m]; bulunamazsa []
%   bilgi : sure [s], maliyet [m], uzunluk [m], uzunluk_ham [m],
%           is_yuku (RRT*: yineleme, D* Lite: genisletilen dugum), artimli

t0 = tic;
bilgi = struct('sure',0,'maliyet',inf,'uzunluk',NaN,'uzunluk_ham',NaN, ...
               'is_yuku',0,'artimli',false,'basari',false);
switch a.tur
    case 'rrtstar'
        [yol, b] = rrt_yildiz(Gs, bas, hedef, res, a);
        bilgi.maliyet = b.maliyet;
        bilgi.is_yuku = b.iter;
        bilgi.ilk_sure = b.ilk_sure;
        durum = [];

    case 'dstarlite'
        boyut = size(Gs);
        bas_ij = dunya2hucre(bas, res, boyut);
        hed_ij = dunya2hucre(hedef, res, boyut);
        hed_lin = sub2ind(boyut, hed_ij(1), hed_ij(2));
        if isempty(durum) || durum.hedef ~= hed_lin || ~isequal([durum.ny durum.nx], boyut)
            durum = dstar_lite('baslat', Gs, bas_ij, hed_ij);
        else
            durum = dstar_lite('guncelle', durum, Gs, bas_ij);
            bilgi.artimli = true;
        end
        [yij, c] = dstar_lite('yol', durum);
        bilgi.is_yuku = durum.son_genisletilen;
        if isempty(yij)
            yol = [];
        else
            yol = [(yij(:,2)-0.5)*res, (yij(:,1)-0.5)*res];
            yol(1,:) = bas;  yol(end,:) = hedef;     % hucre merkezi yerine gercek uclar
            bilgi.maliyet = c*res;
        end
    otherwise
        error('planla: bilinmeyen planlayici %s', a.tur);
end

if ~isempty(yol)
    bilgi.basari = true;
    bilgi.uzunluk_ham = yol_uzunlugu(yol);
    if a.sadelestir
        yol = yol_sadelestir(yol, Gs, res);
    end
    bilgi.uzunluk = yol_uzunlugu(yol);
end
bilgi.sure = toc(t0);
end
