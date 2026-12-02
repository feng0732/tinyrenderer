#!/usr/bin/env python3 -I
import sys, importlib.util, struct, zlib
spec = importlib.util.spec_from_file_location("tga2png", "/srv/fb2/feng0732/0314-tinyrenderer-1-5c081b15/scratch/tga2png.py")
m = importlib.util.module_from_spec(spec); spec.loader.exec_module(m)
wa,ha,ia = m.read_tga(sys.argv[1]); wb,hb,ib = m.read_tga(sys.argv[2])
W,H=wa,ha
out = bytearray(W*H*4)
xs=[]; ys=[]
for i in range(W*H):
    d = max(abs(ia[i*4+c]-ib[i*4+c]) for c in range(3))
    if d:
        out[i*4:i*4+4] = bytes([255,0,255,255])  # magenta mark
        xs.append(i%W); ys.append(i//W)
    else:
        out[i*4:i*4+4] = ib[i*4:i*4+4]
m.write_png(sys.argv[3], W,H,out)
if xs:
    print(f"diff bbox x[{min(xs)},{max(xs)}] y[{min(ys)},{max(ys)}] count={len(xs)}")
    # histogram by 50px blocks
    from collections import Counter
    c = Counter((x//50*50, y//50*50) for x,y in zip(xs,ys))
    for k in sorted(c, key=lambda k:-c[k])[:12]:
        print(f"  block x{k[0]}-{k[0]+49} y{k[1]}-{k[1]+49}: {c[k]}")
