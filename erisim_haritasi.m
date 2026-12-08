function R = erisim_haritasi(Gs, bas_ij)
%ERISIM_HARITASI  Baslangic hucresinden erisilebilen bos hucreler (4-komsuluk)
%   Gs     : sisirilmis izgara (true = gecilemez)
%   bas_ij : [satir, sutun]
%   R      : logical, true = erisilebilir
%   Genislik oncelikli arama; her adimda yalnizca on cephe genisletilir.

[ny, nx] = size(Gs);
R = false(ny, nx);
if Gs(bas_ij(1), bas_ij(2)), return; end

bos = ~Gs;
% Kenarlara tasmayi onlemek icin bir hucrelik dolu cerceve
bos([1 end], :) = false;  bos(:, [1 end]) = false;

% 4-komsuluk: capraz kose gecislerini saymaz (planlayicilardaki kose kesme
% kisitiyla tutarli, ihtiyatli bir erisilebilirlik testi)
ofs = [-1, 1, -ny, ny];
on  = sub2ind([ny nx], bas_ij(1), bas_ij(2));
R(on) = true;
while ~isempty(on)
    aday = bsxfun(@plus, on(:), ofs);
    aday = unique(aday(:));
    aday = aday(bos(aday) & ~R(aday));
    R(aday) = true;
    on = aday;
end
end
