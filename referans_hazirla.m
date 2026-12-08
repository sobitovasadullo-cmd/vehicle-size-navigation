function ref = referans_hazirla(yol, ds, yumusatma_m)
%REFERANS_HAZIRLA  Planlayici yolunu (cokgen) takip referansina cevirir
%   ref = referans_hazirla(yol, 0.05, 0.5)
%   yol         : [n x 2] [m]
%   ds          : yeniden ornekleme araligi [m]
%   yumusatma_m : kose yumusatma penceresi [m] (her iki kontrolcu icin ayni)
%   ref alanlari: x, y, psi, kappa (egrilik), s (yay uzunlugu), n, ds

% tekrar eden noktalari at
d = [1; hypot(diff(yol(:,1)), diff(yol(:,2)))];
yol = yol(d > 1e-9, :);
if size(yol,1) < 2
    yol = [yol; yol + [1e-3 0]];
end
s = [0; cumsum(hypot(diff(yol(:,1)), diff(yol(:,2))))];
L = s(end);
n = max(3, ceil(L/ds) + 1);
si = linspace(0, L, n)';
x = interp1(s, yol(:,1), si, 'linear');
y = interp1(s, yol(:,2), si, 'linear');

% kose yumusatma (hareketli ortalama; uc noktalar korunur)
w = max(1, round(yumusatma_m/ds));
if w > 1 && n > w
    x0 = x(1); y0 = y(1); x1 = x(end); y1 = y(end);
    x = movmean(x, w);  y = movmean(y, w);
    x(1) = x0; y(1) = y0; x(end) = x1; y(end) = y1;
end

psi_u = unwrap(atan2(gradient(y), gradient(x)));
kappa = gradient(psi_u) ./ max(gradient(si), 1e-9);
kappa = movmean(kappa, max(1, w));

ref.x = x;  ref.y = y;  ref.psi = wrapToPi_(psi_u);  ref.kappa = kappa;
ref.s = si; ref.n = n;  ref.ds = L/(n-1);
end

function a = wrapToPi_(a)
a = atan2(sin(a), cos(a));
end
