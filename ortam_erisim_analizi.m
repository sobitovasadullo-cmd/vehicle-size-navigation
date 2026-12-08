function A = ortam_erisim_analizi(ortam, s, sinif_listesi)
%ORTAM_ERISIM_ANALIZI  Her arac sinifi icin haritanin ne kadari erisilebilir?
%   A = ortam_erisim_analizi(ortam, s, {'kucuk','orta'})
%   A(k).serbest_oran : baslangictan erisilebilen bos alan / toplam bos alan
%   A(k).hedef_erisim : erisilebilen hedef sayisi (ortam.hedefler icinden)
%   A(k).R            : erisim haritasi (cizim icin)
%   Bu analiz gercek haritayla yapilir (planlayici bilmez); haritanin
%   o arac icin ne kadar "dar" oldugunu tanimlar.

bos_toplam = sum(~ortam.G(:));
for k = 1:numel(sinif_listesi)
    p  = arac_parametreleri(sinif_listesi{k});
    r  = p.r_govde + s.guvenlik_payi;
    Gs = harita_sisir(ortam.G, r, ortam.res);
    R  = erisim_haritasi(Gs, dunya2hucre(ortam.baslangic, ortam.res, size(ortam.G)));
    hij = dunya2hucre(ortam.hedefler, ortam.res, size(ortam.G));
    hidx = sub2ind(size(R), hij(:,1), hij(:,2));

    A(k).sinif        = p.kisa;            %#ok<AGROW>
    A(k).sisirme_r    = r;
    A(k).serbest_oran = sum(R(:)) / bos_toplam;
    A(k).hedef_erisim = sum(R(hidx));
    A(k).hedef_toplam = size(ortam.hedefler,1);
    A(k).R            = R;
end
end
