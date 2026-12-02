// Characterization harness for the CURRENT rasterize behavior.
#include "../our_gl.h"
#include <algorithm>
#include <cstdio>
#include <vector>

extern mat<4,4> Viewport;
extern std::vector<double> zbuffer;

struct MarkerShader : IShader {
    TGAColor color{0,0,255,255};
    std::pair<bool,TGAColor> fragment(const vec3 /*bar*/) const override {
        return {false, color};
    }
};

static void make_tri(Triangle t, double x0,double y0,double x1,double y1,double x2,double y2) {
    t[0] = vec4{x0,y0,0,1}; t[1] = vec4{x1,y1,0,1}; t[2] = vec4{x2,y2,0,1};
}

// Run one triangle alone into a fresh framebuffer; return coverage mask (R channel==255).
static std::vector<uint8_t> coverage(const Triangle& t, int W, int H) {
    init_zbuffer(W, H);
    Viewport = mat<4,4>{{{1,0,0,0},{0,1,0,0},{0,0,1,0},{0,0,0,1}}}; // screen == clip.xy
    TGAImage fb(W, H, TGAImage::RGB, TGAColor{0,0,0,255});
    MarkerShader sh;
    rasterize(t, sh, fb);
    std::vector<uint8_t> mask(W*H, 0);
    for (int y=0;y<H;y++) for (int x=0;x<W;x++)
        mask[x+y*W] = (fb.get(x,y)[2] == 255) ? 1 : 0; // R channel (BGRA index 2)
    return mask;
}

static void print_mask(const std::vector<uint8_t>& m, int W, int H, const char* name) {
    printf("--- %s ---\n", name);
    for (int y=H-1;y>=0;y--) {
        printf("y=%2d ", y);
        for (int x=0;x<W;x++) putchar(m[x+y*W] ? '#' : '.');
        putchar('\n');
    }
    printf("      ");
    for (int x=0;x<W;x++) printf("%d", x%10);
    printf("\n");
}

int main() {
    const int W=8,H=8;
    Triangle Ta, Tb;
    make_tri(Ta, 1,1, 5,1, 5,5); // CCW lower-right of diagonal (1,1)-(5,5)
    make_tri(Tb, 1,1, 5,5, 1,5); // CCW upper-left
    auto ma = coverage(Ta,W,H);
    auto mb = coverage(Tb,W,H);
    print_mask(ma,W,H,"Ta diag lower-right (1,1)(5,1)(5,5) CCW det+16");
    print_mask(mb,W,H,"Tb diag upper-left (1,1)(5,5)(1,5) CCW det+16");
    int both=0;
    for (int i=0;i<W*H;i++) if (ma[i]&&mb[i]) both++;
    printf("pixels claimed by BOTH diagonal triangles (separate runs): %d\n\n", both);

    Triangle Hb, Ht;
    make_tri(Hb, 1,3, 5,3, 3,1); // below horizontal edge y=3, CW det -8
    make_tri(Ht, 1,3, 5,3, 3,5); // above, CCW det +8
    auto mhb = coverage(Hb,W,H);
    auto mht = coverage(Ht,W,H);
    print_mask(mhb,W,H,"H-bottom (1,3)(5,3)(3,1) CW det-8");
    print_mask(mht,W,H,"H-top    (1,3)(5,3)(3,5) CCW det+8");
    printf("H-bottom covered=%zu  H-top covered=%zu\n\n",
           std::count(mhb.begin(),mhb.end(),1), std::count(mht.begin(),mht.end(),1));

    Triangle Vl, Vr;
    make_tri(Vl, 3,1, 3,5, 1,3); // left of vertical edge x=3
    make_tri(Vr, 3,1, 3,5, 5,3); // right
    auto mvl = coverage(Vl,W,H);
    auto mvr = coverage(Vr,W,H);
    print_mask(mvl,W,H,"V-left  (3,1)(3,5)(1,3)");
    print_mask(mvr,W,H,"V-right (3,1)(3,5)(5,3)");
    auto det2 = [](Triangle& t){ return (t[1].x-t[0].x)*(t[2].y-t[0].y)-(t[1].y-t[0].y)*(t[2].x-t[0].x); };
    printf("V-left det=%.1f covered=%zu ; V-right det=%.1f covered=%zu\n\n",
        det2(Vl), std::count(mvl.begin(),mvl.end(),1),
        det2(Vr), std::count(mvr.begin(),mvr.end(),1));

    Triangle D1, D2;
    make_tri(D1, 1,1, 3,3, 5,5);   // collinear
    make_tri(D2, 2,2, 2,2, 4,4);   // repeated vertex
    auto md1 = coverage(D1,W,H);
    auto md2 = coverage(D2,W,H);
    printf("degenerate collinear covered=%zu ; repeated covered=%zu\n",
        std::count(md1.begin(),md1.end(),1), std::count(md2.begin(),md2.end(),1));
    return 0;
}
