#!/usr/bin/env python3 -I
# Minimal TGA (uncompressed/RLE, RGB/RGBA/grayscale) -> PNG converter, pure stdlib.
import sys, struct, zlib

def read_tga(path):
    with open(path,'rb') as f: data=f.read()
    idlen, cmaptype, dtype = data[0], data[1], data[2]
    cmaporig, cmaplen, cmapdepth = struct.unpack_from('<HHB', data, 3)
    xorig, yorig, w, h, bpp, desc = struct.unpack_from('<HHHHBB', data, 8)
    off = 18 + idlen + (cmaplen*(cmapdepth//8) if cmaptype else 0)
    px = data[off:]
    if dtype == 2 or dtype == 3:
        raw = px[:w*h*(bpp//8)]
    elif dtype == 10 or dtype == 11:
        raw = bytearray(); i=0
        while len(raw) < w*h*(bpp//8):
            hdr = px[i]; i+=1
            if hdr & 0x80:
                n = (hdr & 0x7f)+1
                chunk = px[i:i+(bpp//8)]; i += bpp//8
                raw += chunk*n
            else:
                n = hdr+1
                raw += px[i:i+n*(bpp//8)]; i += n*(bpp//8)
    else:
        raise SystemExit(f"unsupported tga type {dtype}")
    ch = bpp//8
    img = bytearray(w*h*4)
    for y in range(h):
        for x in range(w):
            s = (y*w+x)*ch
            d = (y*w+x)*4
            if ch == 1:  # grayscale
                v = raw[s]; img[d:d+4] = bytes([v,v,v,255])
            elif ch == 3:  # BGR
                img[d:d+4] = bytes([raw[s+2], raw[s+1], raw[s], 255])
            elif ch == 4:  # BGRA
                img[d:d+4] = bytes([raw[s+2], raw[s+1], raw[s], raw[s+3]])
    # origin: bit5 of descriptor: 0 = bottom-left (data row 0 is bottom) -> flip vertically
    if not (desc & 0x20):
        out = bytearray(w*h*4)
        for y in range(h):
            out[y*w*4:(y+1)*w*4] = img[(h-1-y)*w*4:(h-y)*w*4]
        img = out
    if desc & 0x10:  # right-to-left -> flip horizontally
        out = bytearray(w*h*4)
        for y in range(h):
            for x in range(w):
                out[(y*w+x)*4:(y*w+x+1)*4] = img[(y*w+(w-1-x))*4:(y*w+(w-x))*4]
        img = out
    return w,h,img

def write_png(path,w,h,img):
    def chunk(t,d):
        return struct.pack('>I',len(d))+t+d+struct.pack('>I',zlib.crc32(t+d)&0xffffffff)
    raw = bytearray()
    for y in range(h):
        raw.append(0)
        raw += img[y*w*4:(y+1)*w*4]
    png = b'\x89PNG\r\n\x1a\n' + chunk(b'IHDR', struct.pack('>IIBBBBB',w,h,8,6,0,0,0))
    png += chunk(b'IDAT', zlib.compress(bytes(raw),6)) + chunk(b'IEND', b'')
    with open(path,'wb') as f: f.write(png)

if __name__ == '__main__':
    w,h,img = read_tga(sys.argv[1])
    write_png(sys.argv[2],w,h,img)
    print(f"{sys.argv[1]} -> {sys.argv[2]} {w}x{h}")
