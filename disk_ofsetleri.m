function ofs = disk_ofsetleri(r, res)
%DISK_OFSETLERI  r [m] yaricapli diskin hucre ofsetleri [di dj]
k = ceil(r/res);
[dj, di] = meshgrid(-k:k, -k:k);
ic = di.^2 + dj.^2 <= (r/res)^2;
ofs = [di(ic), dj(ic)];
end
