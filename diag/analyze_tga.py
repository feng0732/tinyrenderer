#!/usr/bin/env python3
"""Minimal TGA reader for the frames produced by this repo's TGAImage writer.
Usage: python3 -I analyze_tga.py framebuffer.tga [--map]
Decodes RLE/raw TGA and reports the bounding box of non-background pixels,
plus a coarse ASCII map in *viewer* orientation (row 0 of the TGA buffer is
the bottom row when descriptor bit 0x20 is clear, which is what this writer
emits with vflip=True).
"""
import struct, sys

def read_tga(path):
    with open(path, 'rb') as f:
        hdr = f.read(18)
        idlen, cmaptype, dtype = hdr[0], hdr[1], hdr[2]
        cmaporig, cmaplen, cmapdepth = struct.unpack('<HHB', hdr[3:8])
        xorig, yorig, w, h, bpp, desc = struct.unpack('<HHHHBB', hdr[8:18])
        f.seek(18 + idlen)
        nchan = bpp // 8
        npix = w * h
        buf = bytearray()
        if dtype == 2 or dtype == 3:
            buf = bytearray(f.read(npix * nchan))
        elif dtype == 10 or dtype == 11:
            while len(buf) < npix * nchan:
                ch = f.read(1)[0]
                if ch < 128:
                    cnt = ch + 1
                    buf += f.read(cnt * nchan)
                else:
                    cnt = ch - 127
                    px = f.read(nchan)
                    buf += px * cnt
        else:
            raise SystemExit(f'unsupported dtype {dtype}')
    return dict(w=w, h=h, bpp=bpp, desc=desc, dtype=dtype, buf=buf, nchan=nchan)

def px(img, x, y):
    # buffer index uses y as stored row index (rasterizer coordinate)
    i = (x + y * img['w']) * img['nchan']
    return tuple(img['buf'][i:i+3])  # B,G,R

def main():
    path = sys.argv[1]
    show_map = '--map' in sys.argv
    img = read_tga(path)
    w, h, desc = img['w'], img['h'], img['desc']
    print(f'{path}: {w}x{h} bpp={img["bpp"]} dtype={img["dtype"]} descriptor=0x{desc:02x} '
          f'origin={"TOP-LEFT" if desc & 0x20 else "BOTTOM-LEFT"}')
    # background color used by main.cpp: {177,195,209,255} stored BGRA -> B=177,G=195,R=209
    bg = (177, 195, 209)  # as (B,G,R)
    minx, maxx, miny, maxy = w, -1, h, -1
    count = 0
    for y in range(h):
        for x in range(w):
            b, g, r = px(img, x, y)[:3]
            if abs(b-bg[0]) + abs(g-bg[1]) + abs(r-bg[2]) > 12:
                count += 1
                minx, maxx = min(minx, x), max(maxx, x)
                miny, maxy = min(miny, y), max(maxy, y)
    print(f'non-bg pixels: {count}  buffer-row bbox x[{minx},{maxx}] y[{miny},{maxy}]')
    if show_map:
        # ASCII map in viewer orientation: print top row of the *viewed* image first.
        # Writer emits descriptor 0x00 (bottom-left origin): stored row y=h-1 is TOP of view.
        cols, rows = 72, 36
        print('ASCII map (top of viewed image at top), # = non-background:')
        for ry in range(rows):
            y = int((rows - 1 - ry) * h / rows)  # stored row for this viewed scanline
            line = []
            for rx in range(cols):
                x = int(rx * w / cols)
                b, g, r = px(img, x, y)[:3]
                line.append(' ' if abs(b-bg[0])+abs(g-bg[1])+abs(r-bg[2]) <= 12 else '#')
            print(''.join(line))

if __name__ == '__main__':
    main()
