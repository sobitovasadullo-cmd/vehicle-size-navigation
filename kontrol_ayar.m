function c = kontrol_ayar(tur, p, dt)
%KONTROL_AYAR  Kontrolcu parametreleri (arac sinifina gore olceklenir)
%   c = kontrol_ayar('purepursuit' | 'mpc', p, dt)
%   Olcekleme kurali: uzunluk parametreleri arac boyutuna (L, W), zaman
%   parametreleri saniyeye baglidir. Boylece iki arac ayni kurallarla
%   ayarlanmis olur; hicbiri ayri ayri elle ayarlanmaz.

c.tur   = lower(tur);
c.v_ref = 0.7 * p.v_max;            % ileri hiz (tezle ayni oran)
c.dt    = dt;
% Hizalama modu (her iki kontrolcu icin ayni): yon hatasi buyukse yerinde don
c.hiza_gir  = deg2rad(60);
c.hiza_cik  = deg2rad(20);
c.hiza_w    = 0.6 * p.omega_max;
c.ara_pencere = 2.0;                 % [m] en yakin nokta arama penceresi

switch c.tur
    case 'purepursuit'
        % Coulter (1992). Ileri bakis mesafesi hiza bagli, en az arac boyu.
        c.t_ileri  = 1.5;                       % [s]
        c.Ld       = max(p.L, c.t_ileri * c.v_ref);

    case 'mpc'
        % Dogrusal takip hatasi modeli + motor gecikmesi (Klancar & Skrjanc, 2007 tabanli)
        % z = [e_y; e_psi; omega],  u = omega_komut
        c.N  = 30;                              % ongoru ufku (30 x 0.05 s = 1.5 s)
        % Boyutsuz agirliklar: e_y / W, e_psi [rad], u / omega_max
        c.q_ey   = 20;
        c.q_epsi = 5;
        c.r_u    = 1;
        c.r_du   = 20;
        c.iter   = 60;                          % kutu kisitli QP icin FISTA yineleme sayisi
        v = c.v_ref;  tau = p.tau;
        A = eye(3) + dt*[0 v 0; 0 0 1; 0 0 -1/tau];
        B = [0; 0; dt/tau];
        N = c.N;
        Phi = zeros(3*N, 3);  Gam = zeros(3*N, N);  Ak = eye(3);
        for k = 1:N
            Ak = A*Ak;
            Phi(3*k-2:3*k, :) = Ak;
            for j = 1:k
                Gam(3*k-2:3*k, j) = A^(k-j) * B;
            end
        end
        % egrilik etkisi: e_psi(k+1) += -dt*v*kappa_k  ->  G_kap * kappa_vektoru
        Gk = zeros(3*N, N);
        E = [0; -dt*v; 0];
        for k = 1:N
            for j = 1:k
                Gk(3*k-2:3*k, j) = A^(k-j) * E;
            end
        end
        Qz = diag([c.q_ey/p.W^2, c.q_epsi, 0]);
        Qb = kron(eye(N), Qz);
        Dd = eye(N) - diag(ones(N-1,1), -1);    % u_k - u_{k-1}
        r_u  = c.r_u  / p.omega_max^2;
        r_du = c.r_du / p.omega_max^2;
        c.H   = 2*(Gam'*Qb*Gam + r_u*eye(N) + r_du*(Dd'*Dd));
        c.Phi = Phi;  c.Gam = Gam;  c.Gk = Gk;  c.Qb = Qb;  c.Dd = Dd;  c.r_du = r_du;
        c.Lip = max(eig(c.H));
        c.umax = p.omega_max;

    otherwise
        error('Kontrolcu: purepursuit | mpc');
end
end
