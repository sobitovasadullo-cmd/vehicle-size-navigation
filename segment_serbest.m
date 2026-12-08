function ok = segment_serbest(Gs, p1, p2, res)
%SEGMENT_SERBEST  p1-p2 dogru parcasi sisirilmis haritada engelsiz mi?
%   Parca, yarim hucre araliklarla orneklenir.
[ny, nx] = size(Gs);
L = hypot(p2(1)-p1(1), p2(2)-p1(2));
n = max(2, ceil(L/(0.5*res)) + 1);
t = linspace(0, 1, n);
x = p1(1) + t*(p2(1)-p1(1));
y = p1(2) + t*(p2(2)-p1(2));
j = floor(x/res) + 1;  i = floor(y/res) + 1;
if any(i < 1 | i > ny | j < 1 | j > nx), ok = false; return; end
ok = ~any(Gs(i + (j-1)*ny));
end
