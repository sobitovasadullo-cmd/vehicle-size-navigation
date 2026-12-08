function L = yol_uzunlugu(yol)
%YOL_UZUNLUGU  Cokgen yolun toplam uzunlugu [m]
if size(yol,1) < 2, L = 0; return; end
L = sum(hypot(diff(yol(:,1)), diff(yol(:,2))));
end
