#!/usr/bin/env python3 -I
import sys, importlib.util
spec = importlib.util.spec_from_file_location("tga2png", "/srv/fb2/feng0732/0314-tinyrenderer-1-5c081b15/scratch/tga2png.py")
m = importlib.util.module_from_spec(spec); spec.loader.exec_module(m)
# args: tga1 tga2 out_png x0 y0 x1 y1 scale
p1,p2,out,x0,y0,x1,y1,sc = sys.argv[1],sys.argv[2],sys.argv[3],*map(int,sys.argv[4:])
w1,h1,i1 = m.read_tga(p1); w2,h2,i2 = m.read_tga(p2)
cw,ch = x1-x0, y1-y0; S=sc
W,H = cw*S*2+20, ch*S+10
canvas = bytearray(W*H*4)
def put(dst,Wd,Hd,img,w,h,ox,oy):
    for y in range(ch):
        for x in range(cw):
            for sy in range(S):
                for sx in range(S):
                    dx=(ox+x*S+sx); dy=(oy+y*S+sy)
                    si=((y0+y)*w+(x0+x))*4; di=(dy*Wd+dx)*4
                    dst[di:di+4]=img[si:si+4]
put(canvas,W,H,i1,w1,h1,5,5)
put(canvas,W,H,i2,w2,h2,cw*S+15,5)
m.write_png(out,W,H,canvas)
print("wrote",out,W,H)
