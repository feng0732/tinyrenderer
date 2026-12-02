#!/usr/bin/env python3 -I
import sys, importlib.util
spec = importlib.util.spec_from_file_location("tga2png", "/srv/fb2/feng0732/0314-tinyrenderer-1-5c081b15/scratch/tga2png.py")
m = importlib.util.module_from_spec(spec); spec.loader.exec_module(m)
wa,ha,ia = m.read_tga(sys.argv[1]); wb,hb,ib = m.read_tga(sys.argv[2])
W=wa
for y in range(ha):
    for x in range(wa):
        i=(y*W+x)*4
        d=[abs(ia[i+c]-ib[i+c]) for c in range(3)]
        if max(d):
            # read_tga returns RGBA
            print(f"({x},{y}) base RGBA=({ia[i]},{ia[i+1]},{ia[i+2]}) fixed RGBA=({ib[i]},{ib[i+1]},{ib[i+2]}) d={d}")
