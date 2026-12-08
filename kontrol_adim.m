function [u, kd, bilgi] = kontrol_adim(c, kd, X, ref, p)
%KONTROL_ADIM  Bir kontrol adimi (Pure Pursuit veya MPC)
%   [u, kd, bilgi] = kontrol_adim(c, kd, X, ref, p)
%   c   : kontrol_ayar(...) ciktisi
%   kd  : kontrolcu durumu ([] ile baslayin)
%   X   : arac durumu [x; y; psi; v; omega]
%   ref : referans_hazirla(...) ciktisi
%   u   : tekerlek hizlari [v_sol; v_sag]
%   bilgi: e_y, e_psi, w_komut, v_komut, i_yakin, hiza (mod), sure [s], bitti

t0 = tic;
if isempty(kd)
    kd.i = 1;  kd.hiza = false;  kd.u_onceki = 0;
    if isfield(c, 'N'), kd.U = zeros(c.N, 1); else, kd.U = 0; end
end

% ---- en yakin referans noktasi (ileriye dogru pencere) ----
m  = max(5, round(c.ara_pencere/ref.ds));
i1 = max(1, kd.i - 5);  i2 = min(ref.n, kd.i + m);
[~, j] = min((ref.x(i1:i2)-X(1)).^2 + (ref.y(i1:i2)-X(2)).^2);
kd.i = i1 + j - 1;
i = kd.i;

% ---- takip hatalari ----
e_y   = (X(2)-ref.y(i))*cos(ref.psi(i)) - (X(1)-ref.x(i))*sin(ref.psi(i));
e_psi = atan2(sin(X(3)-ref.psi(i)), cos(X(3)-ref.psi(i)));

% ---- hizalama modu (ortak kural) ----
if ~kd.hiza && abs(e_psi) > c.hiza_gir, kd.hiza = true;  end
if  kd.hiza && abs(e_psi) < c.hiza_cik, kd.hiza = false; end

if kd.hiza
    v = 0;  w = -sign(e_psi) * c.hiza_w;
else
    v = c.v_ref;
    switch c.tur
        case 'purepursuit'
            % Ileri bakis noktasi: yol uzerinde Ld kadar ileri
            k = min(ref.n, i + round(c.Ld/ref.ds));
            dx = ref.x(k) - X(1);  dy = ref.y(k) - X(2);
            Ld = max(hypot(dx, dy), 1e-3);
            alfa = atan2(dy, dx) - X(3);
            alfa = atan2(sin(alfa), cos(alfa));
            w = v * 2*sin(alfa) / Ld;

        case 'mpc'
            N = c.N;
            z0 = [e_y; e_psi; X(5)];
            % ufuk boyunca referans egriligi (on izleme)
            adim = c.v_ref * c.dt / ref.ds;
            idx  = min(ref.n, round(i + (0:N-1)'*adim));
            kap  = ref.kappa(idx);
            serbest = c.Phi*z0 + c.Gk*kap;
            e1 = zeros(N,1); e1(1) = 1;
            f = 2*(c.Gam'*c.Qb*serbest - c.r_du*(c.Dd'*e1)*kd.u_onceki);
            % kutu kisitli QP: FISTA (onceki cozumden sicak baslangic)
            U = [kd.U(2:N); kd.U(N)];
            Y = U;  t = 1;
            for it = 1:c.iter
                Un = Y - (c.H*Y + f)/c.Lip;
                Un = max(min(Un, c.umax), -c.umax);
                tn = (1 + sqrt(1 + 4*t^2))/2;
                Y  = Un + ((t-1)/tn)*(Un - U);
                U  = Un;  t = tn;
            end
            kd.U = U;
            w = U(1);
    end
end

[u, v_gercek, w_gercek] = tekerlek_hizlari(v, w, p);
kd.u_onceki = w_gercek;

bilgi.e_y = e_y;  bilgi.e_psi = e_psi;  bilgi.w_komut = w_gercek;  bilgi.v_komut = v_gercek;
bilgi.i_yakin = i;  bilgi.hiza = kd.hiza;
bilgi.bitti = (i >= ref.n - 1) && hypot(X(1)-ref.x(end), X(2)-ref.y(end)) < max(0.2, p.L);
bilgi.sure = toc(t0);
end
