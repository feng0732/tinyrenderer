#!/usr/bin/env python3 -I
import sys, importlib.util
spec = importlib.util.spec_from_file_location("tga2png", "/srv/fb2/feng0732/0314-tinyrenderer-1-5c081b15/scratch/tga2png.py")
m = importlib.util.module_from_spec(spec); spec.loader.exec_module(m)

def load(p):
    w,h,img = m.read_tga(p)
    return w,h,img
for a,b in zip(sys.argv[1::2], sys.argv[2::2]):
    wa,ha,ia = load(a); wb,hb,ib = load(b)
    assert (wa,ha)==(wb,hb), (a,b,(wa,ha),(wb,hb))
    n=wa*ha; diff_px=0; maxd=0; sumd=0; changed_channels=0
    edgeish=0
    for i in range(n):
        d = [abs(ia[i*4+c]-ib[i*4+c]) for c in range(3)]
        md = max(d)
        if md:
            diff_px += 1; maxd=max(maxd,md); sumd+=sum(d); changed_channels+=sum(1 for x in d if x)
    print(f"{a.split('/')[-1]} vs {b.split('/')[-1]}: {diff_px}/{n} pixels differ ({100*diff_px/n:.3f}%), max channel diff={maxd}, mean abs channel diff over changed px={sumd/max(1,changed_channels):.2f}")
