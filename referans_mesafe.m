function D = referans_mesafe(Gs, hedef_ij)
%REFERANS_MESAFE  D* Lite'i dogrulamak icin bagimsiz en kisa mesafe hesabi
%   Vektorel Bellman-Ford: tum hucrelerde ayni anda gevsetme, degisim
%   kalmayana kadar. D* Lite ile ayni kurallar (8-komsuluk, kose kesme
%   yasak, kenar dolu). Yavas ama basit ve hatasiz: yalnizca test icin.
[ny, nx] = size(Gs);
B = Gs;  B([1 end],:) = true;  B(:,[1 end]) = true;
D = inf(ny, nx);  D(hedef_ij(1), hedef_ij(2)) = 0;
dr = [-1 1 0 0 -1 -1 1 1];  dc = [0 0 -1 1 -1 1 -1 1];
cst = [1 1 1 1 sqrt(2) sqrt(2) sqrt(2) sqrt(2)];
I = 2:ny-1;  J = 2:nx-1;
while true
    eski = D;
    for k = 1:8
        komsuD = D(I+dr(k), J+dc(k));
        gec = ~B(I+dr(k), J+dc(k)) & ~B(I, J);
        if k > 4
            gec = gec & ~B(I+dr(k), J) & ~B(I, J+dc(k));
        end
        aday = komsuD + cst(k);
        aday(~gec) = inf;
        blok = D(I, J);
        D(I, J) = min(blok, aday);
    end
    D(hedef_ij(1), hedef_ij(2)) = 0;
    if isequal(D, eski), break; end
end
end
