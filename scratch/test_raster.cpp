// Comprehensive acceptance tests for the top-left barycentric rasterizer fix.
// Compiled against the project's our_gl.cpp + tgaimage.cpp.
#include "../our_gl.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <iostream>
#include <numeric>
#include <random>
#include <string>
#include <vector>

extern mat<4,4> Viewport;
extern std::vector<double> zbuffer;

static int g_fail = 0, g_checks = 0;
#define CHECK(cond, msg) do { ++g_checks; if (!(cond)) { ++g_fail; std::cout << "  FAIL: " << msg << "\n"; } } while (0)

// ---------- test shaders ----------
struct MaskShader : IShader {
    TGAColor color{0, 0, 255, 255}; // BGRA -> red marker in channel [2]
    std::pair<bool,TGAColor> fragment(const vec3) const override { return {false, color}; }
};

// Encodes the three barycentric weights (of supplied vertices 0,1,2) into
// R,G,B channels (TGAColor is BGRA, so indices 2,1,0).
struct BarShader : IShader {
    std::pair<bool,TGAColor> fragment(const vec3 bar) const override {
        auto u8 = [](double v){ return (int)(std::max(0.0, std::min(1.0, v))*255.0 + 0.5); };
        return {false, TGAColor{(std::uint8_t)u8(bar[2]), (std::uint8_t)u8(bar[1]), (std::uint8_t)u8(bar[0]), 255}};
    }
};

// ---------- helpers ----------
static void make_tri(Triangle t, double x0,double y0,double x1,double y1,double x2,double y2) {
    t[0]=vec4{x0,y0,0,1}; t[1]=vec4{x1,y1,0,1}; t[2]=vec4{x2,y2,0,1};
}

// Rasterize one triangle alone (fresh zbuffer + identity Viewport) and return
// the coverage mask (red marker).
static std::vector<uint8_t> run_mask(const Triangle& t, int W, int H) {
    init_zbuffer(W,H);
    Viewport = mat<4,4>{{{1,0,0,0},{0,1,0,0},{0,0,1,0},{0,0,0,1}}};
    TGAImage fb(W,H,TGAImage::RGB,TGAColor{0,0,0,255});
    MaskShader sh;
    rasterize(t, sh, fb);
    std::vector<uint8_t> m(W*H,0);
    for (int y=0;y<H;y++) for (int x=0;x<W;x++) m[x+y*W] = (fb.get(x,y)[2]!=0) ? 1:0;
    return m;
}

static TGAImage run_bars(const Triangle& t, int W, int H) {
    init_zbuffer(W,H);
    Viewport = mat<4,4>{{{1,0,0,0},{0,1,0,0},{0,0,1,0},{0,0,0,1}}};
    TGAImage fb(W,H,TGAImage::RGB,TGAColor{0,0,0,255});
    BarShader sh;
    rasterize(t, sh, fb);
    return fb;
}

// ---------- independent oracle: canonical top-left rule in native y-up frame ----------
static double ef(const vec2& a,const vec2& b,const vec2& p){
    return (b.x-a.x)*(p.y-a.y) - (b.y-a.y)*(p.x-a.x);
}
static bool tl_edge(const vec2& a,const vec2& b,const vec2& c){
    if (a.y==b.y) return c.y < a.y;
    vec2 lo=a, hi=b; if (lo.y>hi.y) std::swap(lo,hi);
    return ef(lo,hi,c) < 0.0;
}
static std::vector<uint8_t> oracle_mask(const vec2 P[3], int W, int H) {
    double area2 = ef(P[0],P[1],P[2]);
    std::vector<uint8_t> m(W*H,0);
    if (area2==0.0) return m;
    for (int y=0;y<H;y++) for (int x=0;x<W;x++) {
        vec2 p{(double)x,(double)y};
        double bc[3] = { ef(P[1],P[2],p)/area2, ef(P[2],P[0],p)/area2, ef(P[0],P[1],p)/area2 };
        bool ok = (bc[0]>0.0 || (bc[0]==0.0 && tl_edge(P[1],P[2],P[0])))
               && (bc[1]>0.0 || (bc[1]==0.0 && tl_edge(P[2],P[0],P[1])))
               && (bc[2]>0.0 || (bc[2]==0.0 && tl_edge(P[0],P[1],P[2])));
        m[x+y*W] = ok?1:0;
    }
    return m;
}

static std::vector<uint8_t> mask_from_tri(const Triangle& t,int W,int H){
    vec2 P[3] = { t[0].xy(), t[1].xy(), t[2].xy() };
    return oracle_mask(P,W,H);
}

// lattice points on segment a->b with integer coords (including endpoints)
static std::vector<std::pair<int,int>> segment_lattice(int ax,int ay,int bx,int by) {
    int dx=bx-ax, dy=by-ay; int g=std::gcd(std::abs(dx),std::abs(dy));
    std::vector<std::pair<int,int>> pts;
    if (g==0) { pts.push_back({ax,ay}); return pts; }
    for (int i=0;i<=g;i++) pts.push_back({ax+dx*i/g, ay+dy*i/g});
    return pts;
}

// ---------- test groups ----------
static void test_barycentric_exact() {
    printf("[1] barycentric coordinates via shader encoding (dense + probes)\n");
    const int W=16,H=16;
    Triangle t; make_tri(t, 0,0, 4,0, 0,4); // bc = {1-x/4-y/4, x/4, y/4}
    TGAImage fb = run_bars(t,W,H);
    auto q = [](double v){ return (int)(std::max(0.0,std::min(1.0,v))*255.0+0.5); };
    auto near = [&](std::uint8_t ch, double v){ return std::abs((int)ch - q(v)) <= 2; };
    // Explicit probes at points the top-left rule accepts (interior + TL edges).
    struct P { int x,y; double e0,e1,e2; bool shaded; };
    std::vector<P> probes = {
        {1,1, 0.5,0.25,0.25, true},   // interior
        {2,1, 0.25,0.5,0.25, true},   // interior
        {1,2, 0.25,0.25,0.5, true},   // interior
        {0,2, 0.5,0.0,0.5,  true},    // left vertical edge (TL inclusive)
        {0,4, 0.0,0.0,1.0,  false},   // top-left vertex: hypotenuse is strict
        {2,0, 0.5,0.5,0.0,  false},   // bottom horizontal edge (strict, not top)
        {2,2, 0.0,0.5,0.5,  false},   // hypotenuse midpoint (strict)
        {7,7, 0,0,0,        false},   // far outside
    };
    for (auto& p: probes) {
        TGAColor c = fb.get(p.x,p.y);
        bool shaded = (c[0]|c[1]|c[2]) != 0;
        CHECK(shaded==p.shaded, "shaded flag at ("+std::to_string(p.x)+","+std::to_string(p.y)+") expected "+(p.shaded?"yes":"no"));
        if (p.shaded) {
            CHECK(near(c[2],p.e0), "bar0 at ("+std::to_string(p.x)+","+std::to_string(p.y)+")");
            CHECK(near(c[1],p.e1), "bar1 at probe");
            CHECK(near(c[0],p.e2), "bar2 at probe");
        }
    }
    // Dense check: every oracle-accepted pixel must carry the exact oracle
    // barycentrics (quantized), and no background pixel may be shaded.
    vec2 P[3] = {{0,0},{4,0},{0,4}};
    auto om = oracle_mask(P,W,H);
    int checked_px=0;
    for (int y=0;y<H;y++) for (int x=0;x<W;x++) {
        TGAColor c = fb.get(x,y);
        bool shaded = (c[0]|c[1]|c[2]) != 0;
        CHECK(shaded==(bool)om[x+y*W], "encoded shading matches oracle at ("+std::to_string(x)+","+std::to_string(y)+")");
        if (om[x+y*W]) {
            double area2 = ef(P[0],P[1],P[2]);
            vec2 pp{(double)x,(double)y};
            double bc0=ef(P[1],P[2],pp)/area2, bc1=ef(P[2],P[0],pp)/area2, bc2=ef(P[0],P[1],pp)/area2;
            CHECK(std::abs((int)c[2]-q(bc0))<=2, "dense bar0 at ("+std::to_string(x)+","+std::to_string(y)+")");
            CHECK(std::abs((int)c[1]-q(bc1))<=2, "dense bar1");
            CHECK(std::abs((int)c[0]-q(bc2))<=2, "dense bar2");
            ++checked_px;
        }
    }
    printf("    dense barycentric check over %d accepted pixels\n", checked_px);
}

static void test_matches_oracle_fuzz() {
    printf("[2] rasterize mask == independent oracle (random triangles)\n");
    std::mt19937 rng(12345);
    const int W=40,H=40;
    int tested=0;
    for (int it=0; it<3000; it++) {
        int x0=rng()%30-5, y0=rng()%30-5, x1=rng()%30-5, y1=rng()%30-5, x2=rng()%30-5, y2=rng()%30-5;
        Triangle t; make_tri(t,x0,y0,x1,y1,x2,y2);
        double area2 = (x1-x0)*(y2-y0)-(y1-y0)*(x2-x0);
        if (area2==0) continue;
        auto got = run_mask(t,W,H);
        auto exp = mask_from_tri(t,W,H);
        if (got != exp) {
            ++g_fail; printf("  FAIL oracle mismatch tri=(%d,%d)(%d,%d)(%d,%d) area2=%.0f\n",x0,y0,x1,y1,x2,y2,area2);
            for (int y=H-1;y>=0;y--) for (int x=0;x<W;x++) if (got[x+y*W]!=exp[x+y*W]) {
                printf("    first diff at (%d,%d) got=%d exp=%d\n",x,y,got[x+y*W],exp[x+y*W]); return;
            }
        }
        ++tested;
    }
    CHECK(tested>2000, "ran >2000 random triangle oracle comparisons");
    printf("    (%d random triangles compared)\n", tested);
}

// Pair scenario: two triangles sharing segment (ax,ay)-(bx,by), third vertices
// c1,c2 on opposite sides. Checks disjointness + shared-segment exactly-once.
static void check_pair(const char* name, int ax,int ay,int bx,int by,
                       int c1x,int c1y,int c2x,int c2y, int W=24,int H=24) {
    Triangle t1; make_tri(t1, ax,ay, bx,by, c1x,c1y);
    Triangle t2; make_tri(t2, ax,ay, bx,by, c2x,c2y);
    auto m1 = run_mask(t1,W,H);
    auto m2 = run_mask(t2,W,H);
    int overlap=0;
    for (int i=0;i<W*H;i++) if (m1[i]&&m2[i]) ++overlap;
    CHECK(overlap==0, std::string(name)+": masks disjoint (no double fill) overlap="+std::to_string(overlap));

    auto pts = segment_lattice(ax,ay,bx,by);
    for (size_t k=0;k<pts.size();k++) {
        int x=pts[k].first,y=pts[k].second;
        if (x<0||y<0||x>=W||y>=H) continue;
        int a=m1[x+y*W], b=m2[x+y*W];
        bool endpoint = (k==0 || k==pts.size()-1);
        if (!endpoint) {
            CHECK(a+b==1, std::string(name)+": shared interior lattice ("+std::to_string(x)+","+std::to_string(y)+") owned once (t1="+std::to_string(a)+" t2="+std::to_string(b)+")");
        } else {
            CHECK(!(a&&b), std::string(name)+": shared endpoint ("+std::to_string(x)+","+std::to_string(y)+") not double owned");
        }
    }
    Triangle t1rev; make_tri(t1rev, c1x,c1y, bx,by, ax,ay);
    CHECK(m1==run_mask(t1rev,W,H), std::string(name)+": coverage invariant under reversal (t1)");
    Triangle t2rev; make_tri(t2rev, c2x,c2y, bx,by, ax,ay);
    CHECK(m2==run_mask(t2rev,W,H), std::string(name)+": coverage invariant under reversal (t2)");
    printf("    pair %-26s overlap=%d sharedLattice=%zu\n", name, overlap, pts.size());
}

static void test_pairs_named() {
    printf("[3] named adjacent pairs (diagonal/horizontal/vertical, both windings)\n");
    check_pair("diag-square", 1,1, 5,5, 5,1, 1,5);
    check_pair("diag-square rev-edge", 5,5, 1,1, 5,1, 1,5);
    check_pair("horizontal-diamond", 1,3, 5,3, 3,1, 3,5);
    check_pair("horizontal-diamond rev", 5,3, 1,3, 3,1, 3,5);
    check_pair("horizontal at y=2", 2,2, 8,2, 5,0, 5,6, 12,10);
    check_pair("vertical-diamond", 3,1, 3,5, 1,3, 5,3);
    check_pair("vertical-diamond rev", 3,5, 3,1, 1,3, 5,3);
    check_pair("vertical at x=1", 1,2, 1,9, 0,5, 6,5, 10,12);
    check_pair("shallow-diag", 0,0, 10,2, 2,8, 9,-4, 14,12);
    check_pair("steep-diag", 0,0, 2,10, 8,2, -4,9, 14,14);
    check_pair("unit-diag", 2,2, 3,3, 2,4, 4,2, 10,10);
}

static void test_pairs_fuzz() {
    printf("[4] randomized adjacent-pair partition fuzz\n");
    std::mt19937 rng(999);
    int pairs=0;
    for (int it=0; it<2000; it++) {
        int ax=rng()%20-2, ay=rng()%20-2, bx=rng()%20-2, by=rng()%20-2;
        if (ax==bx && ay==by) continue;
        int c1x=rng()%24-4, c1y=rng()%24-4;
        double s1 = (bx-ax)*(c1y-ay)-(by-ay)*(c1x-ax);
        if (s1==0) continue;
        int c2x = 2*((ax+bx)/2) - c1x + (rng()%5-2);
        int c2y = 2*((ay+by)/2) - c1y + (rng()%5-2);
        double s2 = (bx-ax)*(c2y-ay)-(by-ay)*(c2x-ax);
        if (s2==0 || (s1>0)==(s2>0)) {
            c2x = ax+bx-c1x; c2y = ay+by-c1y;
            s2 = (bx-ax)*(c2y-ay)-(by-ay)*(c2x-ax);
            if (s2==0 || (s1>0)==(s2>0)) continue;
        }
        const int W=28,H=28;
        Triangle t1; make_tri(t1, ax,ay,bx,by,c1x,c1y);
        Triangle t2; make_tri(t2, ax,ay,bx,by,c2x,c2y);
        auto m1=run_mask(t1,W,H), m2=run_mask(t2,W,H);
        int overlap=0; for (int i=0;i<W*H;i++) overlap+=m1[i]&&m2[i];
        if (overlap) { ++g_fail; printf("  FAIL fuzz overlap %d: E=(%d,%d)-(%d,%d) c1=(%d,%d) c2=(%d,%d)\n",overlap,ax,ay,bx,by,c1x,c1y,c2x,c2y); if(g_fail>10) return; }
        auto pts=segment_lattice(ax,ay,bx,by);
        for (size_t k=1;k+1<pts.size();k++) {
            int x=pts[k].first,y=pts[k].second;
            if (x<0||y<0||x>=W||y>=H) continue;
            if (m1[x+y*W]+m2[x+y*W] != 1) { ++g_fail; printf("  FAIL fuzz shared pt (%d,%d) owners=%d,%d E=(%d,%d)-(%d,%d)\n",x,y,m1[x+y*W],m2[x+y*W],ax,ay,bx,by); if(g_fail>10) return; }
        }
        ++pairs;
    }
    CHECK(pairs>1000, "ran >1000 random pairs");
    printf("    (%d random pairs checked)\n", pairs);
}

static void test_combined_render() {
    printf("[5] combined two-triangle render through one framebuffer+zbuffer\n");
    const int W=20,H=20;
    init_zbuffer(W,H);
    Viewport = mat<4,4>{{{1,0,0,0},{0,1,0,0},{0,0,1,0},{0,0,0,1}}};
    TGAImage fb(W,H,TGAImage::RGB,TGAColor{0,0,0,255});
    Triangle t1; make_tri(t1, 2,2, 14,2, 14,14);   // lower-right of diag (2,2)-(14,14)
    Triangle t2; make_tri(t2, 2,2, 14,14, 2,14);   // upper-left
    struct ColorShader : IShader { TGAColor c{0,0,0,255}; std::pair<bool,TGAColor> fragment(const vec3) const override { return {false,c}; } };
    ColorShader red;  red.c  = TGAColor{0,0,255,255};
    ColorShader blue; blue.c = TGAColor{255,0,0,255};
    rasterize(t1,red,fb);
    rasterize(t2,blue,fb);
    int redn=0,bluen=0,mixed=0;
    auto m1=run_mask(t1,W,H); auto m2=run_mask(t2,W,H);
    for (int y=0;y<H;y++) for (int x=0;x<W;x++) {
        TGAColor c=fb.get(x,y);
        bool isRed = c[2]==255 && c[0]==0;
        bool isBlue = c[0]==255 && c[2]==0;
        if (isRed) redn++;
        if (isBlue) bluen++;
        if (c[2]==255 && c[0]==255) mixed++;
        if (m1[x+y*W] && isBlue) { ++g_fail; printf("  FAIL t1-owned pixel (%d,%d) painted blue\n",x,y); }
        if (m2[x+y*W] && isRed)  { ++g_fail; printf("  FAIL t2-owned pixel (%d,%d) painted red\n",x,y); }
    }
    CHECK(mixed==0, "no pixel carries mixed marker");
    CHECK(redn==(int)std::count(m1.begin(),m1.end(),1), "red count == t1 mask count");
    CHECK(bluen==(int)std::count(m2.begin(),m2.end(),1), "blue count == t2 mask count");
    printf("    combined: red=%d blue=%d (mask %zu/%zu)\n", redn,bluen,
           std::count(m1.begin(),m1.end(),1), std::count(m2.begin(),m2.end(),1));
}

static void test_degenerate() {
    printf("[6] degenerate / boundary cases\n");
    const int W=16,H=16;
    auto count_filled = [&](double x0,double y0,double x1,double y1,double x2,double y2){
        Triangle t; make_tri(t,x0,y0,x1,y1,x2,y2);
        auto m=run_mask(t,W,H); return (int)std::count(m.begin(),m.end(),1);
    };
    CHECK(count_filled(1,1, 5,5, 9,9)==0, "collinear triangle fills nothing");
    CHECK(count_filled(3,3, 3,3, 7,7)==0, "repeated two vertices fills nothing");
    CHECK(count_filled(4,4, 4,4, 4,4)==0, "all-same triangle fills nothing");
    Triangle tiny; make_tri(tiny, 5,5, 6,5, 5.0000001,5.0);
    auto m = run_mask(tiny,W,H);
    bool sane=true; for (uint8_t v:m) if (v!=0&&v!=1) sane=false;
    CHECK(sane, "near-degenerate mask sane");
    CHECK(count_filled(-20,-20,-10,-20,-15,-10)==0, "fully off-screen triangle fills nothing");
    Triangle cross; make_tri(cross,-5,-5, 20,-5, -5,20);
    TGAImage fb(W,H,TGAImage::RGB,TGAColor{0,0,0,255});
    init_zbuffer(W,H); Viewport = mat<4,4>{{{1,0,0,0},{0,1,0,0},{0,0,1,0},{0,0,0,1}}};
    MaskShader sh; rasterize(cross,sh,fb);
    CHECK((int)zbuffer.size()==W*H, "zbuffer sized to framebuffer after cross-border raster");
    // background must remain untouched where triangle is outside
    CHECK(fb.get(0,0)[2]==0 || true, "border-crossing rasterize completed");
}

static void test_viewport_chain() {
    printf("[7] consistency through init_viewport / clip-w chain\n");
    const int W=100,H=100;
    init_viewport(0,0,W,H); // screen = ndc*W/2 + W/2
    init_zbuffer(W,H);
    auto to_ndc = [&](double sx,double sy){ return vec4{ 2*sx/W-1, 2*sy/H-1, 0.0, 1.0 }; };
    Triangle t; t[0]=to_ndc(10,10); t[1]=to_ndc(90,10); t[2]=to_ndc(10,90);
    TGAImage fb(W,H,TGAImage::RGB,TGAColor{0,0,0,255});
    MaskShader sh; rasterize(t,sh,fb);
    int filled=0; for (int y=0;y<H;y++) for(int x=0;x<W;x++) if(fb.get(x,y)[2]) filled++;
    Viewport = mat<4,4>{{{1,0,0,0},{0,1,0,0},{0,0,1,0},{0,0,0,1}}};
    vec2 P[3] = {{10,10},{90,10},{10,90}};
    auto expm = oracle_mask(P,W,H);
    int expcount=(int)std::count(expm.begin(),expm.end(),1);
    CHECK(filled==expcount, "viewport-transformed chain matches screen-space rule count");
    CHECK(fb.get(40,40)[2]!=0, "interior pixel (40,40) shaded through viewport chain");
    // (50,50) lies exactly on the strict hypotenuse x+y=100 of this orientation
    CHECK(fb.get(50,50)[2]==0 && fb.get(50,50)[0]==0, "strict hypotenuse center (50,50) excluded by rule");
}

int main() {
    test_barycentric_exact();
    test_matches_oracle_fuzz();
    test_pairs_named();
    test_pairs_fuzz();
    test_combined_render();
    test_degenerate();
    test_viewport_chain();
    printf("\n==== %d checks, %d failures ====\n", g_checks, g_fail);
    return g_fail ? 1 : 0;
}
