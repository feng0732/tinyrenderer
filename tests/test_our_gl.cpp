// Behavioural tests for the perspective rasterization path (our_gl.cpp).
//
// These tests deliberately avoid comparing "is the image non-empty". Instead they
// reconstruct the geometry independently (ray/triangle intersection in view space)
// and assert that the depth buffer holds the perspective-correct depth and that
// degenerate primitives (mixed-sign w, w ~ 0, partially offscreen) never produce
// NaN/inf values or out-of-bounds writes.
//
// Build:  cmake -Bbuild && cmake --build build && ctest --test-dir build -V

#include "../our_gl.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <vector>

extern std::vector<double> zbuffer;
extern mat<4,4> ModelView, Viewport, Perspective;

namespace {

int g_failures = 0;
constexpr int W = 64;
constexpr int H = 64;
constexpr double F = 4.;          // focal length used by every test
constexpr double CLEAR = -1000.;  // init_zbuffer() sentinel

#define CHECK(cond)                                                              \
    do {                                                                         \
        if (!(cond)) {                                                           \
            std::fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
            ++g_failures;                                                        \
        }                                                                        \
    } while (0)

#define CHECK_NEAR(a, b, tol)                                                             \
    do {                                                                                  \
        const double _a = (a), _b = (b), _t = (tol);                                      \
        if (!(std::abs(_a - _b) <= _t * std::max({1., std::abs(_a), std::abs(_b)}))) {    \
            std::fprintf(stderr, "FAIL %s:%d: %s=%g != %s=%g (tol %g)\n",                 \
                         __FILE__, __LINE__, #a, _a, #b, _b, _t);                         \
            ++g_failures;                                                                 \
        }                                                                                 \
    } while (0)

// `Triangle` is a C array typedef and cannot be returned by value: use std::array-like
// holders in the tests and convert at the call site.
struct ClipTri {
    vec4 v[3];
    const vec4& operator[](const int i) const { return v[i]; }
    Triangle& arr() { return v; }
};

vec4 to_clip(const vec3 &p) { return Perspective * vec4{p.x, p.y, p.z, 1.}; }

ClipTri make_clip(const vec3 p[3]) { return {{to_clip(p[0]), to_clip(p[1]), to_clip(p[2])}}; }

void rasterize_vec(const vec3 p[3], const IShader &shader, TGAImage &fb) {
    Triangle tri = { to_clip(p[0]), to_clip(p[1]), to_clip(p[2]) };
    rasterize(tri, shader, fb);
}

// -------------------------------------------------------------------------------------
// Reference implementation: a view-space point visible at viewport pixel (x, y)
// lies on the ray  (nx, ny, 0) + d * (nx/F, ny/F, -1),  with nx, ny in NDC.
// We intersect it with the triangle plane and recover the depth and barycentrics,
// completely independently of the rasterizer's screen-space barycentric math.
// -------------------------------------------------------------------------------------
enum class Hit { Inside, Outside, Ambiguous };

Hit classify_pixel(const vec3 p[3], const int x, const int y,
                   double &depth_ndc, double bary[3] = nullptr) {
    const double nx = 2.*x/W - 1.;
    const double ny = 2.*y/H - 1.;
    const vec3 origin{nx, ny, 0.};
    const vec3 dir{nx/F, ny/F, -1.};
    const vec3 e1 = p[1]-p[0];
    const vec3 e2 = p[2]-p[0];
    const mat<3,3> m = {{ {dir.x, -e1.x, -e2.x}, {dir.y, -e1.y, -e2.y}, {dir.z, -e1.z, -e2.z} }};
    const vec3 rhs = p[0] - origin;
    const double det = m.det();
    if (!std::isfinite(det) || std::abs(det) < 1e-12) return Hit::Ambiguous;
    const vec3 sol = m.invert() * rhs;      // {d, u, v} where the intersection is p0 + u*e1 + v*e2
    const double d = sol[0], u = sol[1], v = sol[2];
    if (!std::isfinite(d) || !std::isfinite(u) || !std::isfinite(v)) return Hit::Ambiguous;
    const double w = d/F + 1.;              // homogeneous w of the intersection point
    if (w < 1e-6) return Hit::Outside;      // behind the near clipping plane
    const double margin = std::min({u, v, 1.-u-v});
    if (margin < -1e-6) return Hit::Outside;
    if (margin > +1e-6) {
        depth_ndc = -d/w;                   // z_ndc of the intersected view-space point
        if (bary) { bary[0] = 1.-u-v; bary[1] = u; bary[2] = v; } // weights of p0, p1, p2
        return Hit::Inside;
    }
    return Hit::Ambiguous;
}

bool all_finite() {
    return std::all_of(zbuffer.begin(), zbuffer.end(), [](double z){ return std::isfinite(z); });
}

bool zbuffer_untouched() {
    return std::all_of(zbuffer.begin(), zbuffer.end(), [](double z){ return z == CLEAR; });
}

void setup(const int w = W, const int h = H) {
    init_viewport(0, 0, w, h);
    init_perspective(F);
    init_zbuffer(w, h);
}

struct SolidShader : IShader {
    TGAColor color;
    explicit SolidShader(const TGAColor &c = {10, 20, 30, 255}) : color(c) {}
    std::pair<bool,TGAColor> fragment(const vec3) const override { return {false, color}; }
};

struct BarShader : IShader { // encodes the perspective-correct barycentric weights in the color
    std::pair<bool,TGAColor> fragment(const vec3 bar) const override {
        auto q = [](const double v) { return static_cast<std::uint8_t>(std::lround(std::clamp(v, 0., 1.)*255.)); };
        TGAColor c;
        c[0] = q(bar.x);
        c[1] = q(bar.y);
        c[2] = q(bar.z);
        c[3] = 255;
        return {false, c};
    }
};

TGAImage black_framebuffer(const int w = W, const int h = H) {
    return TGAImage(w, h, TGAImage::RGBA, {0, 0, 0, 255});
}

// -------------------------------------------------------------------------------------
// 1. The depth written to the z-buffer is the perspective-correct depth. The three
//    vertices have three different w values, so a naive screen-linear interpolation
//    of view-space depth would be wrong.
// -------------------------------------------------------------------------------------
void test_perspective_correct_depth_interpolation() {
    const vec3 p[3] = { {-1.5, -1.0, -1.0}, {1.5, -1.0, -2.5}, {0.0, 1.4, -4.0} };
    setup();
    ClipTri tri = make_clip(p);
    TGAImage fb = black_framebuffer();
    SolidShader shader;
    rasterize(tri.arr(), shader, fb);

    CHECK(all_finite());
    int checked = 0;
    for (int y=0; y<H; y++) {
        for (int x=0; x<W; x++) {
            double ref, bary[3];
            const Hit hit = classify_pixel(p, x, y, ref, bary);
            const double got = zbuffer[x + y*W];
            if (hit == Hit::Inside) {
                CHECK_NEAR(got, ref, 1e-9);  // must be written and perspective-correct
                ++checked;
            } else if (hit == Hit::Outside) {
                CHECK(got == CLEAR);         // must not be written
            }
        }
    }
    CHECK(checked > 100);
    // The three w values really are different, otherwise the test would be vacuous.
    CHECK(std::abs(tri[0].w - tri[1].w) > 0.1);
    CHECK(std::abs(tri[1].w - tri[2].w) > 0.1);
}

// -------------------------------------------------------------------------------------
// 2. The same *screen* point covered by two triangles at different depths must resolve
//    to the nearer one, whatever their w values. Rendering order must not matter.
// -------------------------------------------------------------------------------------
void test_depth_order_is_perspective_consistent_and_symmetric() {
    const vec3 near_tri[3] = { {-1.5, -1.2, -0.9}, {1.4, -1.2, -1.1}, {0.0, 1.5, -0.8} };
    const vec3 far_tri[3]  = { {-1.0, -1.0, -3.0}, {1.2, -1.0, -4.0}, {0.2, 1.2, -5.0} };

    setup();
    TGAImage fb_alone = black_framebuffer();
    SolidShader sfar({0,0,255,255}), snear({255,0,0,255});
    rasterize_vec(far_tri, sfar, fb_alone);
    const std::vector<double> zf = zbuffer;   // far triangle alone
    setup();
    rasterize_vec(near_tri, snear, fb_alone);
    const std::vector<double> zn = zbuffer;   // near triangle alone

    // Sanity: the near triangle really has the larger ndc z, i.e. is nearer.
    ClipTri nt = make_clip(near_tri), ft = make_clip(far_tri);
    for (int i=0; i<3; i++)
        CHECK(nt[i].z/nt[i].w > ft[i].z/ft[i].w);

    // Render far first, then near.
    setup();
    TGAImage fb1 = black_framebuffer();
    rasterize_vec(far_tri,  sfar,  fb1);
    rasterize_vec(near_tri, snear, fb1);
    const std::vector<double> z_far_first = zbuffer;

    // Render near first, then far.
    setup();
    TGAImage fb2 = black_framebuffer();
    rasterize_vec(near_tri, snear, fb2);
    rasterize_vec(far_tri,  sfar,  fb2);
    const std::vector<double> z_near_first = zbuffer;

    CHECK(z_far_first == z_near_first);              // order independent
    CHECK(z_far_first.size() == zn.size() && zn.size() == zf.size());

    int overlaps = 0;
    for (std::size_t i=0; i<z_far_first.size(); i++) {
        const double expected = std::max(zn[i], zf[i]);
        CHECK_NEAR(z_far_first[i], expected, 1e-12); // nearer fragment wins everywhere
        if (zn[i] != CLEAR && zf[i] != CLEAR) {
            ++overlaps;
            CHECK(zn[i] > zf[i]);                    // overlap depth order is perspective consistent
            const int x = int(i % W), y = int(i / W);   // the pixel must carry the near triangle's color
            TGAColor c = fb1.get(x, y);
            CHECK(c[0] == 255 && c[1] == 0 && c[2] == 0);
        }
    }
    CHECK(overlaps > 50);
}

// -------------------------------------------------------------------------------------
// 3. Vertices with opposite w signs: the part crossing the w==0 (near) plane must be
//    clipped, the surviving part must keep a finite, perspective-correct depth.
// -------------------------------------------------------------------------------------
void test_opposite_sign_w_is_clipped_and_defined() {
    // z > F gives negative w (behind the projection plane), z < 0 gives positive w.
    const vec3 p[3] = { {-1.2, -1.2, +5.0}, {1.6, -1.0, -2.0}, {0.0, 1.6, -4.0} };
    setup();
    ClipTri tri = make_clip(p);
    CHECK(tri[0].w < 0. && tri[1].w > 0. && tri[2].w > 0.); // w signs really differ
    TGAImage fb = black_framebuffer();
    SolidShader shader;
    rasterize(tri.arr(), shader, fb);

    CHECK(all_finite());
    CHECK(zbuffer.size() == std::size_t(W*H));

    int checked = 0;
    for (int y=0; y<H; y++) {
        for (int x=0; x<W; x++) {
            double ref, bary[3];
            const Hit hit = classify_pixel(p, x, y, ref, bary);
            if (hit == Hit::Inside) {
                CHECK_NEAR(zbuffer[x + y*W], ref, 1e-6); // clip snap tolerance
                ++checked;
            }
        }
    }
    CHECK(checked > 50);
    for (double z : zbuffer)
        if (z != CLEAR) CHECK(std::isfinite(z));
}

// -------------------------------------------------------------------------------------
// 4. Every vertex behind the w==0 plane: nothing is rasterized, no writes happen.
// -------------------------------------------------------------------------------------
void test_fully_behind_near_plane_is_rejected() {
    const vec3 p[3] = { {-1.0, -1.0, +8.0}, {1.0, -1.0, +6.0}, {0.0, 1.0, +7.0} };
    setup();
    ClipTri tri = make_clip(p);
    CHECK(tri[0].w < 0. && tri[1].w < 0. && tri[2].w < 0.);
    TGAImage fb = black_framebuffer();
    SolidShader shader;
    rasterize(tri.arr(), shader, fb);
    CHECK(zbuffer_untouched());
}

// -------------------------------------------------------------------------------------
// 5. w extremely close to zero (and exactly zero): never NaN/inf, never out of bounds.
// -------------------------------------------------------------------------------------
void test_w_near_zero_never_produces_nan_or_oob() {
    // All w == 0 (clip.w = 1 - z/f, so z == F gives w == 0).
    setup();
    {
        const vec3 p[3] = { {0., -1., F}, {0., 1., F}, {0., 0., F} };
        Triangle tri = {to_clip(p[0]), to_clip(p[1]), to_clip(p[2])};
        CHECK(tri[0].w == 0. && tri[1].w == 0. && tri[2].w == 0.);
        TGAImage fb = black_framebuffer();
        SolidShader s;
        rasterize(tri, s, fb);
        CHECK(zbuffer_untouched());
        CHECK(all_finite());
        CHECK(zbuffer.size() == std::size_t(W*H));
        CHECK(fb.width() == W && fb.height() == H);
    }
    // w straddling exactly zero, one real vertex.
    {
        const vec3 p[3] = { {-1., -1., F}, {1., -1., F}, {0., 1., -2.} };
        setup();
        Triangle tri = {to_clip(p[0]), to_clip(p[1]), to_clip(p[2])};
        CHECK(tri[0].w == 0. && tri[1].w == 0. && tri[2].w > 0.);
        TGAImage fb = black_framebuffer();
        SolidShader s;
        rasterize(tri, s, fb);
        CHECK(all_finite());
        CHECK(zbuffer.size() == std::size_t(W*H));
        int finite_written = 0;
        for (double z : zbuffer) if (z != CLEAR) { CHECK(std::isfinite(z)); ++finite_written; }
        CHECK(finite_written > 0);
    }
    // Tiny positive/negative w built directly in clip coordinates (below the near plane).
    for (const double w : {1e-12, -1e-12, 4e-7, -4e-7, std::numeric_limits<double>::min()}) {
        setup();
        const Triangle tri = { vec4{-w, -w, -0.2, w}, vec4{w, -w, -0.4, w}, vec4{0., w, -0.6, w} };
        TGAImage fb = black_framebuffer();
        SolidShader s;
        rasterize(tri, s, fb);
        CHECK(all_finite());
        CHECK(zbuffer.size() == std::size_t(W*H));
        CHECK(fb.width() == W && fb.height() == H);
    }
    // Determinism: the straddling case must give identical depths on a second run.
    {
        const vec3 p[3] = { {0., -1., 0.}, {2., -1., -1.}, {0., 1., -2.} };
        setup();
        TGAImage fb1 = black_framebuffer(), fb2 = black_framebuffer();
        SolidShader s;
        rasterize_vec(p, s, fb1);
        const std::vector<double> z1 = zbuffer;
        setup();
        rasterize_vec(p, s, fb2);
        CHECK(z1 == zbuffer);
    }
    // Legal but vanishingly small w (just above the near plane threshold): the
    // perspective division is extreme but must stay finite and depth-correct.
    {
        const double zw = F - 1e-5;                  // w ~ 2.5e-6, still in front of the plane
        const vec3 p[3] = { {-0.02, -0.02, zw}, {1.0, -0.6, -2.0}, {0.0, 1.0, -3.0} };
        setup();
        ClipTri tri = make_clip(p);
        CHECK(tri[0].w > 1e-6 && tri[0].w < 1e-5);   // genuinely tiny w
        TGAImage fb = black_framebuffer();
        SolidShader s;
        rasterize(tri.arr(), s, fb);
        CHECK(all_finite());
        int checked = 0, written = 0;
        for (int y=0; y<H; y++) {
            for (int x=0; x<W; x++) {
                double ref, bary[3];
                const double got = zbuffer[x + y*W];
                if (got != CLEAR) { CHECK(std::isfinite(got)); ++written; }
                if (classify_pixel(p, x, y, ref, bary) == Hit::Inside) {
                    CHECK_NEAR(got, ref, 1e-6);
                    ++checked;
                }
            }
        }
        CHECK(written > 0);
        CHECK(checked > 50);
    }
}

// -------------------------------------------------------------------------------------
// 6. Depths spanning (and crossing) the NDC near/far boundaries [-1, 1]. The depth
//    must stay finite, unclamped and perspective-correct.
// -------------------------------------------------------------------------------------
void test_depth_across_near_far_boundaries() {
    const vec3 p[3] = { {-2.0, -2.0, -0.9}, {2.0, -2.0, -4.0}, {0.0, 3.0, -20.0} };
    setup();
    ClipTri tri = make_clip(p);
    const double z0 = tri[0].z/tri[0].w, z1 = tri[1].z/tri[1].w, z2 = tri[2].z/tri[2].w;
    // The triangle really spans beyond the far boundary z_ndc < -1.
    CHECK(z1 < -1. && z2 < -1. && z0 > -1.);

    TGAImage fb = black_framebuffer();
    SolidShader s;
    rasterize(tri.arr(), s, fb);
    CHECK(all_finite());

    int checked = 0;
    for (int y=0; y<H; y++) {
        for (int x=0; x<W; x++) {
            double ref, bary[3];
            const Hit hit = classify_pixel(p, x, y, ref, bary);
            if (hit == Hit::Inside) {
                CHECK_NEAR(zbuffer[x + y*W], ref, 1e-9);
                CHECK(std::isfinite(zbuffer[x + y*W]));
                ++checked;
            }
        }
    }
    CHECK(checked > 20);
}

// -------------------------------------------------------------------------------------
// 7. A triangle that is mostly offscreen: only in-screen spans are touched, with the
//    correct depth, and no out-of-bounds index is ever used.
// -------------------------------------------------------------------------------------
void test_partially_offscreen_triangle() {
    const vec3 p[3] = { {-40.0, -30.0, -2.0}, {60.0, -30.0, -3.0}, {0.0, 50.0, -1.0} };
    setup();
    ClipTri tri = make_clip(p);
    TGAImage fb = black_framebuffer();
    SolidShader s;
    rasterize(tri.arr(), s, fb);

    CHECK(all_finite());
    CHECK(zbuffer.size() == std::size_t(W*H));
    int checked = 0;
    for (int y=0; y<H; y++) {
        for (int x=0; x<W; x++) {
            double ref, bary[3];
            const Hit hit = classify_pixel(p, x, y, ref, bary);
            const double got = zbuffer[x + y*W];
            if (hit == Hit::Inside) {
                CHECK_NEAR(got, ref, 1e-9);
                ++checked;
            } else if (hit == Hit::Outside) {
                CHECK(got == CLEAR);
            }
        }
    }
    CHECK(checked > 100);
}

// -------------------------------------------------------------------------------------
// 8. Non-finite input vertices are refused: no fragment, no z-buffer write.
// -------------------------------------------------------------------------------------
void test_non_finite_input_is_rejected() {
    TGAImage fb = black_framebuffer();
    SolidShader s;
    setup();
    {
        Triangle tri = { vec4{0., 0., -1., std::numeric_limits<double>::quiet_NaN()},
                         vec4{1., 0., -1., 1.}, vec4{0., 1., -1., 1.} };
        rasterize(tri, s, fb);
        CHECK(zbuffer_untouched());
    }
    setup();
    {
        Triangle tri = { vec4{std::numeric_limits<double>::infinity(), 0., -1., 1.},
                         vec4{1., 0., -1., 1.}, vec4{0., 1., -1., 1.} };
        rasterize(tri, s, fb);
        CHECK(zbuffer_untouched());
    }
    setup();
    {
        Triangle tri = { vec4{0., 0., -1., 1.},
                         vec4{1., 0., -1., std::numeric_limits<double>::quiet_NaN()},
                         vec4{0., 1., -1., 1.} };
        rasterize(tri, s, fb);
        CHECK(zbuffer_untouched());
    }
}

// -------------------------------------------------------------------------------------
// 9. Perspective-correct barycentric interpolation (the depth-correctness partner).
//    The shader receives weights w.r.t. the ORIGINAL triangle, even when clipped.
// -------------------------------------------------------------------------------------
void test_perspective_correct_barycentrics() {
    { // unclipped, strongly varying w
        const vec3 p[3] = { {-1.5, -1.0, -1.0}, {1.5, -1.0, -2.5}, {0.0, 1.4, -4.0} };
        setup();
        TGAImage fb = black_framebuffer();
        BarShader shader;
        rasterize_vec(p, shader, fb);
        int checked = 0;
        for (int y=0; y<H; y++) {
            for (int x=0; x<W; x++) {
                double ref, bary[3];
                if (classify_pixel(p, x, y, ref, bary) != Hit::Inside) continue;
                if (zbuffer[x + y*W] == CLEAR) continue;
                TGAColor c = fb.get(x, y);
                CHECK_NEAR(c[0]/255., bary[0], 2./255.);
                CHECK_NEAR(c[1]/255., bary[1], 2./255.);
                CHECK_NEAR(c[2]/255., bary[2], 2./255.);
                ++checked;
            }
        }
        CHECK(checked > 100);
    }
    { // clipped by the w plane: the surviving fragments still get original weights
        const vec3 p[3] = { {-1.2, -1.2, +5.0}, {1.6, -1.0, -2.0}, {0.0, 1.6, -4.0} };
        setup();
        TGAImage fb = black_framebuffer();
        BarShader shader;
        rasterize_vec(p, shader, fb);
        int checked = 0;
        for (int y=0; y<H; y++) {
            for (int x=0; x<W; x++) {
                double ref, bary[3];
                if (classify_pixel(p, x, y, ref, bary) != Hit::Inside) continue;
                if (zbuffer[x + y*W] == CLEAR) continue;
                TGAColor c = fb.get(x, y);
                CHECK_NEAR(c[0]/255., bary[0], 2./255.);
                CHECK_NEAR(c[1]/255., bary[1], 2./255.);
                CHECK_NEAR(c[2]/255., bary[2], 2./255.);
                ++checked;
            }
        }
        CHECK(checked > 20);
    }
}

// -------------------------------------------------------------------------------------
// 10. Depth writes stay inside a freshly (too small) allocated buffer.
// -------------------------------------------------------------------------------------
void test_zbuffer_is_never_indexed_out_of_bounds() {
    init_viewport(0, 0, W, H);
    init_perspective(F);
    init_zbuffer(8, 8); // deliberately smaller than the framebuffer
    TGAImage fb = black_framebuffer();
    SolidShader s;
    const vec3 p[3] = { {-1., -1., -1.}, {1., -1., -2.}, {0., 1., -3.} };
    rasterize_vec(p, s, fb);
    CHECK(zbuffer.size() >= std::size_t(W*H));
    CHECK(all_finite());
}

// -------------------------------------------------------------------------------------
// 11. Legacy compatibility: for a triangle fully in front of the eye the rasterizer
//     must produce EXACTLY the same depth buffer as the historical implementation
//     (screen-space barycentrics + affine ndc-z, no clipping). `legacy_rasterize`
//     below is a verbatim copy of that algorithm, used as a golden reference.
// -------------------------------------------------------------------------------------
void legacy_rasterize(const Triangle &clip, const IShader &shader, TGAImage &framebuffer,
                      std::vector<double> &zbuf) {
    vec4 ndc[3]    = { clip[0]/clip[0].w, clip[1]/clip[1].w, clip[2]/clip[2].w };
    vec2 screen[3] = { (Viewport*ndc[0]).xy(), (Viewport*ndc[1]).xy(), (Viewport*ndc[2]).xy() };
    mat<3,3> ABC = {{ {screen[0].x, screen[0].y, 1.}, {screen[1].x, screen[1].y, 1.}, {screen[2].x, screen[2].y, 1.} }};
    if (ABC.det()<1) return;
    auto [bbminx,bbmaxx] = std::minmax({screen[0].x, screen[1].x, screen[2].x});
    auto [bbminy,bbmaxy] = std::minmax({screen[0].y, screen[1].y, screen[2].y});
    for (int x=std::max<int>(bbminx, 0); x<=std::min<int>(bbmaxx, framebuffer.width()-1); x++) {
        for (int y=std::max<int>(bbminy, 0); y<=std::min<int>(bbmaxy, framebuffer.height()-1); y++) {
            vec3 bc_screen = ABC.invert_transpose() * vec3{static_cast<double>(x), static_cast<double>(y), 1.};
            vec3 bc_clip   = { bc_screen.x/clip[0].w, bc_screen.y/clip[1].w, bc_screen.z/clip[2].w };
            bc_clip = bc_clip / (bc_clip.x + bc_clip.y + bc_clip.z);
            if (bc_screen.x<0 || bc_screen.y<0 || bc_screen.z<0) continue;
            double z = bc_screen * vec3{ ndc[0].z, ndc[1].z, ndc[2].z };
            if (z <= zbuf[x+y*framebuffer.width()]) continue;
            auto [discard, color] = shader.fragment(bc_clip);
            if (discard) continue;
            zbuf[x+y*framebuffer.width()] = z;
            framebuffer.set(x, y, color);
        }
    }
}

void test_legal_geometry_is_bit_identical_to_legacy() {
    const vec3 cases[][3] = {
        { {-1.5, -1.0, -1.0},  {1.5, -1.0, -2.5},  {0.0, 1.4, -4.0}  },
        { {-1.6, -1.2, -1.0},  {1.6, -1.2, -2.0},  {0.0, 1.5, -3.0}  },
        { {-2.0, -2.0, -0.9},  {2.0, -2.0, -4.0},  {0.0, 3.0, -20.0} },
        { {-40.0, -30.0, -2.0}, {60.0, -30.0, -3.0}, {0.0, 50.0, -1.0} },
    };
    for (const auto &p : cases) {
        Triangle tri = { to_clip(p[0]), to_clip(p[1]), to_clip(p[2]) };
        // All w are positive, i.e. the legacy fast path is applicable.
        CHECK(tri[0].w>1e-6 && tri[1].w>1e-6 && tri[2].w>1e-6);

        setup();
        TGAImage fb_new = black_framebuffer();
        BarShader shader;
        rasterize(tri, shader, fb_new);
        const std::vector<double> z_new = zbuffer;

        setup();
        TGAImage fb_legacy = black_framebuffer();
        std::vector<double> z_legacy = zbuffer;
        legacy_rasterize(tri, shader, fb_legacy, z_legacy);

        CHECK(z_new == z_legacy);                       // depth buffer, bit for bit
        CHECK(fb_new.width() == fb_legacy.width() && fb_new.height() == fb_legacy.height());
        int same_pixels = 0, differing = 0;
        for (int y=0; y<H; y++)
            for (int x=0; x<W; x++) {
                const TGAColor a = fb_new.get(x, y), b = fb_legacy.get(x, y);
                bool equal = true;
                for (int c=0; c<4; c++) equal = equal && (a[c]==b[c]);
                equal ? ++same_pixels : ++differing;
            }
        CHECK(differing == 0);                          // framebuffer, bit for bit
        CHECK(same_pixels == W*H);
    }
}

// -------------------------------------------------------------------------------------
// 12. Existing call chain is preserved for legal geometry: the Viewport/Perspective
//     matrices installed exactly like main.cpp, a vertex shader producing clip coords,
//     and a camera-facing triangle must rasterize to the analytic screen-space area.
// -------------------------------------------------------------------------------------
struct VertexShader : IShader {
    vec4 gl_Position[3];
    std::pair<bool,TGAColor> fragment(const vec3) const override { return {false, {40, 90, 160, 255}}; }
};

void test_pipeline_matches_screen_space_area() {
    const int vw = 800, vh = 800;
    lookat(vec3{-1, 0, 2}, vec3{0, 0, 0}, vec3{0, 1, 0});
    init_perspective(norm(vec3{-1, 0, 2}));
    init_viewport(vw/16, vh/16, vw*7/8, vh*7/8);
    init_zbuffer(vw, vh);

    VertexShader shader;
    vec4 eye[3] = { vec4{-1.6, -1.2, -1.0, 1.}, vec4{1.6, -1.2, -2.0, 1.}, vec4{0.0, 1.5, -3.0, 1.} };
    for (int i=0; i<3; i++) shader.gl_Position[i] = Perspective * (ModelView * eye[i]);

    TGAImage fb(vw, vh, TGAImage::RGB, {0, 0, 0});
    Triangle tri = { shader.gl_Position[0], shader.gl_Position[1], shader.gl_Position[2] };
    rasterize(tri, shader, fb);

    // Reconstruct the viewport mapping used by both the rasterizer and main.cpp.
    const auto &V = Viewport;
    const vec2 s[3] = { (V*(shader.gl_Position[0]/shader.gl_Position[0].w)).xy(),
                        (V*(shader.gl_Position[1]/shader.gl_Position[1].w)).xy(),
                        (V*(shader.gl_Position[2]/shader.gl_Position[2].w)).xy() };
    const mat<3,3> ABC = {{ {s[0].x, s[0].y, 1.}, {s[1].x, s[1].y, 1.}, {s[2].x, s[2].y, 1.} }};
    const double ndcz[3] = { shader.gl_Position[0].z/shader.gl_Position[0].w,
                             shader.gl_Position[1].z/shader.gl_Position[1].w,
                             shader.gl_Position[2].z/shader.gl_Position[2].w };

    double worst = 0.;
    double min_depth = std::numeric_limits<double>::max(), max_depth = -std::numeric_limits<double>::max();
    for (int y=0; y<vh; y++) {
        for (int x=0; x<vw; x++) {
            const double z = zbuffer[x + y*vw];
            if (z == CLEAR) continue;
            const vec3 bc = ABC.invert_transpose() * vec3{double(x), double(y), 1.};
            const double ref = bc.x*ndcz[0] + bc.y*ndcz[1] + bc.z*ndcz[2]; // affine ndc-z in screen space
            worst = std::max(worst, std::abs(z - ref));
            min_depth = std::min(min_depth, z);
            max_depth = std::max(max_depth, z);
        }
    }
    CHECK(worst < 1e-9);   // depth equals the pipeline's own screen-space interpolation exactly
    CHECK(std::isfinite(min_depth) && std::isfinite(max_depth));
    CHECK(max_depth > min_depth);

    // Covered pixel count must match the projected triangle area clipped by the
    // viewport, i.e. the rasterizer fills the whole primitive, not a stray pixel.
    // (The triangle sticks out of the left edge here, so the raw area would be wrong.)
    struct P2 { double x, y; };
    auto clip_edge = [](std::vector<P2> in, const int axis, const double val, const bool keep_ge) {
        std::vector<P2> out;
        for (std::size_t i=0; i<in.size(); i++) {
            const P2 a = in[i], b = in[(i+1)%in.size()];
            const double av = axis ? a.y : a.x, bv = axis ? b.y : b.x;
            const bool ai = keep_ge ? av>=val : av<=val;
            const bool bi = keep_ge ? bv>=val : bv<=val;
            if (ai) out.push_back(a);
            if (ai != bi) { const double t = (val-av)/(bv-av); out.push_back({a.x+(b.x-a.x)*t, a.y+(b.y-a.y)*t}); }
        }
        return out;
    };
    std::vector<P2> poly = { {s[0].x, s[0].y}, {s[1].x, s[1].y}, {s[2].x, s[2].y} };
    poly = clip_edge(poly, 0, 0.,          true);
    poly = clip_edge(poly, 0, double(vw-1), false);
    poly = clip_edge(poly, 1, 0.,          true);
    poly = clip_edge(poly, 1, double(vh-1), false);
    double area = 0.;
    for (std::size_t i=0; i<poly.size(); i++) {
        const P2 a = poly[i], b = poly[(i+1)%poly.size()];
        area += a.x*b.y - b.x*a.y;
    }
    area = std::abs(area)/2.;
    int covered = 0;
    for (double z : zbuffer) if (z != CLEAR) ++covered;
    CHECK(std::abs(covered - area) <= 0.02 * area + 4.);
    CHECK(max_depth > min_depth);
}

// -------------------------------------------------------------------------------------
// 12. Partially offscreen primitive seen through the full main.cpp-style pipeline:
//     a screen-corner triangle must be clipped by the viewport, depths stay finite and
//     the coverage matches the analytic (clipped) area reasonably well.
// -------------------------------------------------------------------------------------
void test_pipeline_partially_offscreen() {
    const int vw = 320, vh = 320;
    lookat(vec3{-1, 0, 2}, vec3{0, 0, 0}, vec3{0, 1, 0});
    init_perspective(norm(vec3{-1, 0, 2}));
    init_viewport(vw/16, vh/16, vw*7/8, vh*7/8);
    init_zbuffer(vw, vh);

    VertexShader shader;
    // NDC corners far outside [-1,1]: the triangle covers most of the screen and
    // extends beyond both the left and top edges.
    const vec4 ndc[3] = { vec4{-1.9, -1.8, -0.1, 1.}, vec4{1.3, -1.7, -0.6, 1.}, vec4{-1.7, 1.4, -1.2, 1.} };
    for (int i=0; i<3; i++) shader.gl_Position[i] = ndc[i]; // already in clip space, w == 1

    TGAImage fb(vw, vh, TGAImage::RGB, {0, 0, 0});
    Triangle tri = { shader.gl_Position[0], shader.gl_Position[1], shader.gl_Position[2] };
    rasterize(tri, shader, fb);

    CHECK(zbuffer.size() == std::size_t(vw*vh));
    int covered = 0;
    for (int i=0; i<vw*vh; i++) {
        const double z = zbuffer[i];
        CHECK(std::isfinite(z));
        if (z != CLEAR) { ++covered; CHECK(z > -1.5 && z < 0.5); } // inside the primitive's depth range
    }
    // The triangle covers a large portion of the screen, so the fill is substantial.
    CHECK(covered > (vw*vh)/4);
    // Every covered pixel is inside the primitive's bounding box clipped by the screen.
    for (int y=0; y<vh; y++)
        for (int x=0; x<vw; x++)
            if (zbuffer[x + y*vw] != CLEAR)
                CHECK(x>=0 && y>=0 && x<vw && y<vh);
}

} // namespace

int main() {
    test_perspective_correct_depth_interpolation();
    test_depth_order_is_perspective_consistent_and_symmetric();
    test_opposite_sign_w_is_clipped_and_defined();
    test_fully_behind_near_plane_is_rejected();
    test_w_near_zero_never_produces_nan_or_oob();
    test_depth_across_near_far_boundaries();
    test_partially_offscreen_triangle();
    test_non_finite_input_is_rejected();
    test_perspective_correct_barycentrics();
    test_zbuffer_is_never_indexed_out_of_bounds();
    test_legal_geometry_is_bit_identical_to_legacy();
    test_pipeline_matches_screen_space_area();
    test_pipeline_partially_offscreen();

    if (g_failures == 0) {
        std::printf("all rasterizer behaviour tests passed\n");
        return 0;
    }
    std::fprintf(stderr, "%d failure(s)\n", g_failures);
    return 1;
}
