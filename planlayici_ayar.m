function a = planlayici_ayar(tur)
%PLANLAYICI_AYAR  Planlayici parametreleri (tum kombinasyonlarda sabit)
%   a = planlayici_ayar('rrtstar') | planlayici_ayar('dstarlite')

switch lower(tur)
    case 'rrtstar'
        a.tur        = 'rrtstar';
        a.adim       = 2.0;     % [m] eta: en buyuk genisleme adimi
        a.hedef_bias = 0.10;    % hedefin ornek olarak secilme olasiligi
        a.max_iter   = 4000;    % yineleme butcesi (her sorguda ayni)
        a.sure_max   = 5.0;     % [s] guvenlik icin ust sure siniri
        a.ilk_cozumde_dur = false;  % false: butce bitene kadar yolu iyilestir (anytime)
        a.gamma      = [];      % bos: serbest alandan otomatik (Karaman & Frazzoli, 2011)
    case 'dstarlite'
        a.tur        = 'dstarlite';
        % D* Lite parametresizdir: 8-komsuluk, oktil sezgisel, kose kesme kisiti
    otherwise
        error('Planlayici turu: rrtstar | dstarlite');
end
a.sadelestir = true;    % gorus hatti kisaltmasi (her iki planlayiciya da ayni uygulanir)
end
