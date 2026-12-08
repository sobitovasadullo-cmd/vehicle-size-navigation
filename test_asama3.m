%% =========================================================
%  ASAMA 3 TESTI: PURE PURSUIT ve MPC (ENGELSIZ REFERANS YOL)
%  - Planlayici ciktisina benzeyen keskin koseli bir yol takip edilir
%  - 2 kontrolcu x 2 arac sinifi
%  - Metrikler: RMSE/MAX e_y, boyutsuz e_y/W, RMSE e_psi, kontrol eforu,
%    gorev suresi, kontrolcu hesap suresi
%% =========================================================
clear; clc; close all;
kok = fileparts(mfilename('fullpath'));
addpath(fullfile(kok,'ayarlar'), fullfile(kok,'kontrol'), fullfile(kok,'model'));

%% ---- 1. Test yolu: 90 ve 45 derecelik koseler (planlayici yoluna benzer) ----
yol = [0 0; 10 0; 10 8; 4 8; 4 14; 12 20; 20 20];
s = senaryo_ayar('orta');
dt = s.dt;
ref = referans_hazirla(yol, 0.05, 0.5);
fprintf('Test yolu: %.1f m, %d referans noktasi\n\n', ref.s(end), ref.n);

siniflar = {'kucuk','orta'};
turler   = {'purepursuit','mpc'};
isimler  = {'Pure Pursuit','MPC'};
S = struct();
fprintf('%-26s | %-12s | %8s | %8s | %7s | %8s | %7s | %6s | %8s\n', 'Arac','Kontrolcu', ...
    'RMSE ey','MAX ey','ey/W','RMSE eps','Efor','Sure','Hesap');
for a = 1:2
    p = arac_parametreleri(siniflar{a});
    for t = 1:2
        c = kontrol_ayar(turler{t}, p, dt);
        X = [ref.x(1)+0.05; ref.y(1)-0.05; ref.psi(1); 0; 0];
        kd = [];
        Nmax = round(3*ref.s(end)/c.v_ref/dt);
        log = zeros(Nmax, 7);      % x y e_y e_psi w hesap hiza
        for k = 1:Nmax
            [u, kd, b] = kontrol_adim(c, kd, X, ref, p);
            log(k,:) = [X(1) X(2) b.e_y b.e_psi b.w_komut b.sure b.hiza];
            if b.bitti, break; end
            X = rk4_adim(X, u, p, dt);
        end
        log = log(1:k,:);
        m.rmse_ey  = sqrt(mean(log(:,3).^2));
        m.max_ey   = max(abs(log(:,3)));
        m.ey_W     = m.rmse_ey / p.W;
        m.rmse_eps = sqrt(mean(rad2deg(log(:,4)).^2));
        m.efor     = sum(log(:,5).^2)*dt;
        m.sure     = k*dt;
        m.hesap_ms = 1000*mean(log(:,6));
        m.bitti    = b.bitti;
        S(a,t).m = m;  S(a,t).log = log;
        fprintf('%-26s | %-12s | %7.3fm | %7.3fm | %7.3f | %7.2f%s | %7.2f | %5.1fs | %6.2fms\n', ...
            p.isim, isimler{t}, m.rmse_ey, m.max_ey, m.ey_W, m.rmse_eps, char(176), m.efor, m.sure, m.hesap_ms);
        if ~m.bitti, fprintf('   UYARI: hedefe ulasilamadi\n'); end
    end
end

%% ---- 2. Cizim ----
figure('Name','Asama 3 - Kontrolculer','Position',[40 60 1400 700],'Color','w');
renk = {[0.85 0.33 0.10], [0.0 0.45 0.74]};
for a = 1:2
    p = arac_parametreleri(siniflar{a});
    subplot(2,2,a); hold on
    plot(ref.x, ref.y, 'k--', 'LineWidth', 1);
    for t = 1:2
        plot(S(a,t).log(:,1), S(a,t).log(:,2), '-', 'Color', renk{t}, 'LineWidth', 1.6);
    end
    axis equal; grid on; box on
    legend({'Referans','Pure Pursuit','MPC'}, 'Location','southeast');
    title(p.isim); xlabel('X [m]'); ylabel('Y [m]');

    subplot(2,2,2+a); hold on
    for t = 1:2
        tt = (0:size(S(a,t).log,1)-1)*dt;
        plot(tt, S(a,t).log(:,3)/p.W, '-', 'Color', renk{t}, 'LineWidth', 1.2);
    end
    plot([0 tt(end)], [0 0], 'k:');
    grid on; box on; xlabel('Zaman [s]'); ylabel('e_y / W [-]');
    title(sprintf('%s: boyutsuz yanal hata', p.isim));
    legend({'Pure Pursuit','MPC'}, 'Location','northeast');
end
saveas(gcf, fullfile(kok, 'asama3_kontrolculer.png'));
fprintf('\nasama3_kontrolculer.png kaydedildi.\n');
