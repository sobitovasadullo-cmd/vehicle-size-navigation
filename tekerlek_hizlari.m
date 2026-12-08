function [u, v, w] = tekerlek_hizlari(v, w, p)
%TEKERLEK_HIZLARI  (v, omega) komutunu tekerlek hizlarina cevirir
%   Once omega sinirlanir; sonra bir tekerlek v_max'i asacaksa donus
%   korunur, ileri hiz dusurulur (her iki kontrolcu icin ayni kural).
%   u = [v_sol; v_sag]
w = max(min(w, p.omega_max), -p.omega_max);
pay = p.v_max - abs(w)*p.W/2;          % donus icin kalan hiz payi
if abs(v) > pay
    v = sign(v) * max(pay, 0);
end
u = [v - w*p.W/2; v + w*p.W/2];
end
