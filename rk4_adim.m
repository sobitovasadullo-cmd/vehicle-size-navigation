function X = rk4_adim(X, u, p, dt)
%RK4_ADIM  Dorduncu derece Runge-Kutta ile bir adim
k1 = arac_dinamigi_4x4(X,          u, p);
k2 = arac_dinamigi_4x4(X + dt/2*k1, u, p);
k3 = arac_dinamigi_4x4(X + dt/2*k2, u, p);
k4 = arac_dinamigi_4x4(X + dt*k3,   u, p);
X  = X + dt/6*(k1 + 2*k2 + 2*k3 + k4);
end
