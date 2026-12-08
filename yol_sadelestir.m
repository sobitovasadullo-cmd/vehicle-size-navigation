function Y = yol_sadelestir(yol, Gs, res)
%YOL_SADELESTIR  Gorus hatti kisaltmasi (her iki planlayiciya ayni uygulanir)
%   Her noktadan, arada engel olmadan dogrudan gorulebilen en uzak noktaya
%   atlanir. Izgara yolunun basamaklarini ve RRT* yolunun gereksiz
%   kirilmalarini ayni kuralla temizler; boylece karsilastirma adil kalir.
n = size(yol,1);
if n <= 2, Y = yol; return; end
Y = yol(1,:);  i = 1;
while i < n
    j = n;
    while j > i+1 && ~segment_serbest(Gs, yol(i,:), yol(j,:), res)
        j = j - 1;
    end
    Y(end+1,:) = yol(j,:); %#ok<AGROW>
    i = j;
end
end
