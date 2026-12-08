function ij = dunya2hucre(q, res, boyut)
%DUNYA2HUCRE  Dunya koordinati [x y] (m) -> izgara hucresi [satir sutun]
%   Hucre (i,j) merkezi: ((j-0.5)res, (i-0.5)res). Sinirlara kirpilir.
j = floor(q(:,1)/res) + 1;
i = floor(q(:,2)/res) + 1;
i = min(max(i, 1), boyut(1));
j = min(max(j, 1), boyut(2));
ij = [i, j];
end
