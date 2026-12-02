// Behavioural coverage for texture-coordinate perspective correction and
// out-of-bounds sampling.  Self-contained (no GoogleTest dependency); build
// with the CMake target `texture_tests` or directly:
//   g++ -std=c++20 -I. tests/test_texture.cpp our_gl.cpp tgaimage.cpp model.cpp -o build/texture_tests
//
// Covered scenarios (task 324):
//   * perspective-correct interpolation with non-linear (per-vertex) w,
//     checked against hand-computed fractions through the real rasterize() chain;
//   * negative UVs, exact 0/1 boundaries and extreme coordinates under the
//     Repeat wrap convention (plus ClampToEdge / MirrorRepeat);
//   * sampler never passes an out-of-range index to TGAImage::get and never
//     reads uninitialised/out-of-bounds texture data;
//   * two adjacent triangles sharing an edge with UVs crossing a wrap seam
//     produce identical, reference-matching samples along the shared edge
//     (wrap happens after perspective interpolation, no interpolation-order
//     cross-triangle jump);
//   * mipmap chain construction (box filter) and cross-level LOD selection at
//     exact thresholds, including wrapped sampling on a selected mip level;
//   * the existing TGAImage::get compatibility path and a real Model +
//     rasterize integration render of obj/floor.obj.

#include <cmath>
#include <cstdio>
#include <cstdint>
#include <fstream>
#include <limits>
#include <string>
#include <vector>

#include "our_gl.h"
#include "model.h"

extern mat<4, 4> ModelView, Perspective; // defined in our_gl.cpp

// ---- tiny test framework --------------------------------------------------

static int g_checks = 0;
static int g_failures = 0;

#define CHECK(cond)                                                                 \
    do {                                                                            \
        ++g_checks;                                                                 \
        if (!(cond)) {                                                              \
            ++g_failures;                                                           \
            std::printf("    FAIL [%s:%d] CHECK(%s)\n", __FILE__, __LINE__, #cond);\
        }                                                                           \
    } while (0)

#define CHECK_NEAR(a, b, eps)                                                       \
    do {                                                                            \
        double _va = static_cast<double>(a);                                        \
        double _vb = static_cast<double>(b);                                       \
        ++g_checks;                                                                 \
        if (std::fabs(_va - _vb) > static_cast<double>(eps)) {                      \
            ++g_failures;                                                           \
            std::printf("    FAIL [%s:%d] CHECK_NEAR(%s, %s, %s): %.17g vs %.17g\n",\
                        __FILE__, __LINE__, #a, #b, #eps, _va, _vb);                 \
        }                                                                           \
    } while (0)

struct TestCase {
    const char *name;
    void (*fn)();
};
static std::vector<TestCase> g_tests;

struct TestRegistrar {
    TestRegistrar(const char *name, void (*fn)()) { g_tests.push_back({name, fn}); }
};

#define TEST(name)                                                                   \
    static void name();                                                             \
    static TestRegistrar g_reg_##name(#name, name);                                 \
    static void name()

// ---- helpers --------------------------------------------------------------

// Build a TGAImage whose blue channel (bgra[0] for RGB) encodes the column
// index and whose red channel encodes 255-column, giving an exact readback of
// which texel column the sampler selected.
static TGAImage make_column_encoded_texture(const int w, const int h) {
    TGAImage img(w, h, TGAImage::RGB, TGAColor{0, 0, 0, 255});
    for (int y = 0; y < h; ++y)
        for (int x = 0; x < w; ++x)
            img.set(x, y, TGAColor{static_cast<std::uint8_t>(x), 0,
                                  static_cast<std::uint8_t>(255 - (x % 256)), 255});
    return img;
}

// Assemble a clip triangle from desired screen-space vertices and per-vertex
// clip w values, using init_viewport(0,0,vw,vh) mapping screen =
// (vw/2*ndc.x + vw/2, vh/2*ndc.y + vh/2).
static void make_clip_from_screen(Triangle &clip, const vec2 screen[3],
                                   const double w[3], const int vw, const int vh) {
    for (int i = 0; i < 3; ++i) {
        const double ndcx = 2.0 * screen[i][0] / vw - 1.0;
        const double ndcy = 2.0 * screen[i][1] / vh - 1.0;
        clip[i] = vec4{ndcx * w[i], ndcy * w[i], 0.0, w[i]};
    }
}

// Shader that perspective-interpolates its raw vertex UVs and samples through
// the production IShader::sample2D entry point.
struct UvSampleShader : IShader {
    vec2 uv[3] = {{0, 0}, {1, 0}, {0, 1}};
    const TGAImage *tex = nullptr;
    std::pair<bool, TGAColor> fragment(const vec3 bar) const override {
        const vec2 u = perspective_interpolate_uv(uv, bar);
        return {false, sample2D(*tex, u)};
    }
};

// Independent reference of the perspective weights (plain scalar math, not
// calling perspective_correct_barycentric).
static void reference_bc_clip(const double lam[3], const double w[3], double out[3]) {
    double q[3];
    double sum = 0.0;
    for (int i = 0; i < 3; ++i) { q[i] = lam[i] / w[i]; sum += q[i]; }
    for (int i = 0; i < 3; ++i) out[i] = q[i] / sum;
}

// ---- 1. Hand-computed perspective correction with non-linear w -------------

TEST(test_hand_computed_perspective_barycentric) {
    // Screen triangle S0=(0,0), S1=(10,0), S2=(0,10); fragment P=(1,1):
    //   lambda = (0.8, 0.1, 0.1)
    // Clip w per vertex is non-linear across the triangle: w = (1, 2, 3).
    const double lam[3] = {0.8, 0.1, 0.1};
    const double w[3]   = {1.0, 2.0, 3.0};

    const vec3 bar = perspective_correct_barycentric(vec3{lam[0], lam[1], lam[2]},
                                                     vec3{w[0], w[1], w[2]});
    double ref[3];
    reference_bc_clip(lam, w, ref);

    for (int i = 0; i < 3; ++i) CHECK_NEAR(bar[i], ref[i], 1e-15);

    // Exact hand fractions: q = (4/5, 1/20, 1/30), sum = 53/60,
    // so b = (48/53, 3/53, 2/53).
    CHECK_NEAR(bar[0], 48.0 / 53.0, 1e-15);
    CHECK_NEAR(bar[1],  3.0 / 53.0, 1e-15);
    CHECK_NEAR(bar[2],  2.0 / 53.0, 1e-15);
    CHECK_NEAR(bar[0] + bar[1] + bar[2], 1.0, 1e-15);

    // Constant w must reduce to ordinary screen barycentrics (linear case).
    const vec3 linear = perspective_correct_barycentric(vec3{0.8, 0.1, 0.1},
                                                        vec3{2.0, 2.0, 2.0});
    CHECK_NEAR(linear[0], 0.8, 1e-15);
    CHECK_NEAR(linear[1], 0.1, 1e-15);
    CHECK_NEAR(linear[2], 0.1, 1e-15);

    // UV interpolation with the hand weights: uv vertices (0,0),(1,0),(0,1)
    // -> (u,v) = (b1, b2) = (3/53, 2/53) (the screen-linear values would be
    // 0.1 and 0.1; perspective correction moves both).
    const vec2 uvs[3] = {{0, 0}, {1, 0}, {0, 1}};
    const vec2 uv = perspective_interpolate_uv(uvs, bar);
    CHECK_NEAR(uv[0], 3.0 / 53.0, 1e-15);
    CHECK_NEAR(uv[1], 2.0 / 53.0, 1e-15);
}

// ---- 2. Full rasterize() chain matches the hand reference ------------------

TEST(test_rasterize_chain_nonlinear_w) {
    constexpr int S = 64;
    init_viewport(0, 0, S, S);
    init_zbuffer(S, S);

    const vec2 screen[3] = {{0, 0}, {10, 0}, {0, 10}};
    const double w[3]    = {1.0, 2.0, 3.0};
    Triangle clip = {};
    make_clip_from_screen(clip, screen, w, S, S);

    TGAImage tex = make_column_encoded_texture(256, 1);
    TGAImage fb(S, S, TGAImage::RGB, TGAColor{0, 0, 0, 255});

    UvSampleShader shader;
    shader.uv[0] = {0, 0};
    shader.uv[1] = {1, 0};
    shader.uv[2] = {0, 1};
    shader.tex = &tex;

    rasterize(clip, shader, fb);

    // Hand-computed expected selected column for each pixel:
    //   P=(1,1): lambda=(.8,.1,.1), b1=3/53      -> trunc(256*3/53)=14
    //   P=(2,1): lambda=(.7,.2,.1), b1=3/25       -> trunc(256*3/25)=30
    //   P=(1,2): lambda=(.7,.1,.2), b1=3/49       -> trunc(256*3/49)=15
    //   P=(2,2): lambda=(.6,.2,.2), b1=3/23        -> trunc(256*3/23)=33
    struct PointExpect { int x, y, col; };
    const PointExpect expects[] = {{1, 1, 14}, {2, 1, 30}, {1, 2, 15}, {2, 2, 33}};
    for (const auto &e : expects) {
        const TGAColor c = fb.get(e.x, e.y);
        CHECK(c[0] == static_cast<std::uint8_t>(e.col));              // encoded column
        CHECK(c[2] == static_cast<std::uint8_t>(255 - e.col));       // encoded counterpart
    }

    // A screen-linear (uncorrected) interpolation would have picked columns
    // 25/51/25/51 at these pixels; the perspective results must differ.
    CHECK(fb.get(1, 1)[0] != 25);
    CHECK(fb.get(2, 2)[0] != 51);
}

// ---- 3. Wrap sampling: negative UVs, exact boundaries, extremes -----------

TEST(test_repeat_wrap_negative_and_boundary) {
    // 4x2 texture: blue channel encodes column as 10+10*x, green encodes row
    // as 20+20*y (so readback identifies the exact selected texel).
    TGAImage img(4, 2, TGAImage::RGB, TGAColor{0, 0, 0, 255});
    for (int y = 0; y < 2; ++y)
        for (int x = 0; x < 4; ++x)
            img.set(x, y, TGAColor{static_cast<std::uint8_t>(10 + 10 * x),
                                   static_cast<std::uint8_t>(20 + 20 * y),
                                   static_cast<std::uint8_t>(x + y), 255});

    auto b = [&](double u, double v) { return sample_texture(img, u, v, WrapMode::Repeat); };
    auto g = [&](double u, double v) { return b(u, v)[1]; };
    auto bl = [&](double u, double v) { return b(u, v)[0]; };

    // Origin and exact boundaries under Repeat: u=1 / v=1 wrap to 0.
    CHECK(bl(0.0, 0.0) == 10);
    CHECK(g(0.0, 0.0) == 20);
    CHECK(bl(1.0, 0.0) == 10);   // exact u == 1 -> column 0
    CHECK(bl(0.0, 1.0) == 10);   // exact v == 1 -> row 0
    CHECK(g(0.0, 1.0) == 20);
    CHECK(bl(1.0, 1.0) == 10);

    // Negative integer coordinates are exact tile boundaries too.
    CHECK(bl(-1.0, 0.0) == 10);
    CHECK(bl(-2.0, 0.0) == 10);
    CHECK(g(0.0, -1.0) == 20);

    // Negative fractional coordinates wrap to the corresponding positive UV.
    // u=-0.25 with width 4: fract=0.75 -> index trunc(0.75*4)=3 -> blue 40.
    CHECK(bl(-0.25, 0.0) == 40);
    // u=+1.25 -> fract 0.25 -> index 1 -> blue 20.
    CHECK(bl(1.25, 0.0) == 20);
    // u=-1.25 -> fract 0.75 -> column 3.
    CHECK(bl(-1.25, 0.0) == 40);
    // v=-0.5 with height 2: fract=0.5 -> index 1 -> green 40.
    CHECK(g(0.0, -0.5) == 40);
    CHECK(g(0.0, 0.5) == 40);
    // Just inside the far edge still addresses the last texel.
    CHECK(bl(0.999, 0.0) == 40);

    // The existing call-chain entry point must apply the same wrap convention.
    CHECK(IShader::sample2D(img, vec2{-0.25, 0.0})[0] == 40);
    CHECK(IShader::sample2D(img, vec2{1.0, 1.0})[0] == 10);

    // Extreme coordinates must resolve to valid texels, never crash or return
    // the out-of-range zero sentinel due to an unchecked conversion/index.
    const double extremes[] = {1e12, -1e12, 1e300, -1e300, 123456789.0, -987654321.0};
    for (double u : extremes)
        for (double v : extremes) {
            const TGAColor c = sample_texture(img, u, v, WrapMode::Repeat);
            CHECK(c[0] == 10 || c[0] == 20 || c[0] == 30 || c[0] == 40);
            CHECK(c[1] == 20 || c[1] == 40);
        }
}

// ---- 4. Other wrap modes and index-range guarantee ------------------------

TEST(test_wrap_modes_and_index_guarantee) {
    TGAImage img(4, 2, TGAImage::RGB, TGAColor{0, 0, 0, 255});
    for (int y = 0; y < 2; ++y)
        for (int x = 0; x < 4; ++x)
            img.set(x, y, TGAColor{static_cast<std::uint8_t>(10 + 10 * x),
                                   static_cast<std::uint8_t>(20 + 20 * y), 0, 255});

    // ClampToEdge: everything outside [0,1] sticks to the edge texels and the
    // exact coordinate 1 maps to the last texel (unlike Repeat).
    CHECK(sample_texture(img, -0.5, -0.5, WrapMode::ClampToEdge)[0] == 10);
    CHECK(sample_texture(img, -0.5, -0.5, WrapMode::ClampToEdge)[1] == 20);
    CHECK(sample_texture(img, 2.0, 2.0, WrapMode::ClampToEdge)[0] == 40);
    CHECK(sample_texture(img, 2.0, 2.0, WrapMode::ClampToEdge)[1] == 40);
    CHECK(sample_texture(img, 1.0, 1.0, WrapMode::ClampToEdge)[0] == 40);
    CHECK(sample_texture(img, 1.0, 1.0, WrapMode::ClampToEdge)[1] == 40);
    CHECK(sample_texture(img, 0.5, 0.0, WrapMode::ClampToEdge)[0] == 30); // idx 2

    // MirrorRepeat triangle wave (period 2): u=-0.25 -> m=0.25 -> idx 1.
    CHECK(sample_texture(img, -0.25, 0.0, WrapMode::MirrorRepeat)[0] == 20);
    CHECK(sample_texture(img, 0.25, 0.0, WrapMode::MirrorRepeat)[0] == 20);
    CHECK(sample_texture(img, 0.75, 0.0, WrapMode::MirrorRepeat)[0] == 40);
    CHECK(sample_texture(img, 1.25, 0.0, WrapMode::MirrorRepeat)[0] == 40); // m=.75
    CHECK(sample_texture(img, 2.0, 0.0, WrapMode::MirrorRepeat)[0] == 10);   // m=0

    // Every computed index is always inside [0, size), for all modes and a
    // broad deterministic coordinate sweep (including non-finite inputs).
    const WrapMode modes[] = {WrapMode::Repeat, WrapMode::ClampToEdge, WrapMode::MirrorRepeat};
    for (WrapMode m : modes) {
        for (int size = 1; size <= 17; ++size) {
            for (int k = -200; k <= 200; ++k) {
                const double u = k / 7.0;
                const int idx = unit_to_texel_index(wrap_unit_coordinate(u, m), size);
                CHECK(idx >= 0 && idx < size);
            }
            for (double bad : {std::nan(""), std::numeric_limits<double>::infinity(),
                               -std::numeric_limits<double>::infinity()}) {
                const int idx = unit_to_texel_index(wrap_unit_coordinate(bad, m), size);
                CHECK(idx >= 0 && idx < size);
            }
        }
    }

    // Empty / default-constructed texture must yield a zero colour, not crash.
    TGAImage empty;
    const TGAColor c = sample_texture(empty, 0.3, 0.7, WrapMode::Repeat);
    CHECK(c[0] == 0 && c[1] == 0 && c[2] == 0);

    // Compatibility path: TGAImage::get keeps its historical bounds contract.
    TGAImage small(2, 2, TGAImage::RGB, TGAColor{9, 9, 9, 255});
    CHECK(small.get(-1, 0)[0] == 0);
    CHECK(small.get(2, 0)[0] == 0);
    CHECK(small.get(0, -1)[0] == 0);
    CHECK(small.get(0, 2)[0] == 0);
    CHECK(small.get(0, 0)[0] == 9);
}

// ---- 5. Cross-triangle shared-edge continuity (interpolation order) --------

TEST(test_cross_triangle_shared_edge_no_jump) {
    constexpr int S = 128;
    init_viewport(0, 0, S, S);

    TGAImage tex = make_column_encoded_texture(256, 1);

    // Shared vertical edge E0=(32,0) <-> E1=(32,64).  Its endpoint UVs are
    // raw values that straddle a Repeat seam: u 0.9 -> 1.1.  The two
    // triangles use identical UVs on the shared endpoints.
    const vec2 e0_uv = {0.9, 0.25};
    const vec2 e1_uv = {1.1, 0.75};
    std::vector<TGAColor> left_edge(65);

    // Left triangle A=(0,0), B=E0=(32,0), C=E1=(32,64); shared edge B-C.
    {
        init_zbuffer(S, S);
        const vec2 screen[3] = {{0, 0}, {32, 0}, {32, 64}};
        const double w[3] = {1, 1, 1};
        Triangle clip = {};
        make_clip_from_screen(clip, screen, w, S, S);
        TGAImage fb(S, S, TGAImage::RGB, TGAColor{255, 0, 255, 255}); // magenta sentinel
        UvSampleShader sh;
        sh.uv[0] = {0.5, 0.5};
        sh.uv[1] = e0_uv;
        sh.uv[2] = e1_uv;
        sh.tex = &tex;
        rasterize(clip, sh, fb);

        for (int y = 0; y <= 64; ++y) {
            const TGAColor c = fb.get(32, y);
            // The shared edge must be covered (not dropped by barycentric sign).
            CHECK(!(c[0] == 255 && c[1] == 0 && c[2] == 255));
            const double t = y / 64.0;
            const double u = (1.0 - t) * e0_uv[0] + t * e1_uv[0];
            const int expect = unit_to_texel_index(wrap_unit_coordinate(u, WrapMode::Repeat), 256);
            CHECK(c[0] == static_cast<std::uint8_t>(expect));
            left_edge[y] = c;
        }
        // Exact seam landmarks.
        CHECK(fb.get(32, 0)[0] == 230);  // u=0.9  -> floor(0.9*256)=230
        CHECK(fb.get(32, 32)[0] == 0);   // u=1.0  -> Repeat wraps to column 0
        CHECK(fb.get(32, 64)[0] == 25);  // u=1.1  -> fract .1 -> floor(25.6)=25
    }

    // Right triangle B=E0=(32,0), D=(64,0), C=E1=(32,64); shared edge B-C
    // appears as vertices 0 and 2.
    std::vector<TGAColor> right_edge(65);
    {
        init_zbuffer(S, S);
        const vec2 screen[3] = {{32, 0}, {64, 0}, {32, 64}};
        const double w[3] = {1, 1, 1};
        Triangle clip = {};
        make_clip_from_screen(clip, screen, w, S, S);
        TGAImage fb(S, S, TGAImage::RGB, TGAColor{255, 0, 255, 255});
        UvSampleShader sh;
        sh.uv[0] = e0_uv;
        sh.uv[1] = {0.5, 0.5};
        sh.uv[2] = e1_uv;
        sh.tex = &tex;
        rasterize(clip, sh, fb);
        for (int y = 0; y <= 64; ++y) right_edge[y] = fb.get(32, y);
    }

    for (int y = 0; y <= 64; ++y) {
        const TGAColor &l = left_edge[y];
        const TGAColor &r = right_edge[y];
        CHECK(l[0] == r[0]); // identical samples on the shared edge
        CHECK(l[1] == r[1]);
        CHECK(l[2] == r[2]);
    }
}

// ---- 6. Mipmap chain construction and cross-level selection --------------

TEST(test_mipmap_chain_box_filter) {
    // 4x4 source with a known 2x2 block at the origin.
    TGAImage src(4, 4, TGAImage::RGB, TGAColor{0, 0, 0, 255});
    for (int y = 0; y < 4; ++y)
        for (int x = 0; x < 4; ++x)
            src.set(x, y, TGAColor{static_cast<std::uint8_t>(10 * x + 5 * y),
                                   static_cast<std::uint8_t>(x + y), 128, 255});
    // Overwrite the origin 2x2 block blue channel with exact values.
    src.set(0, 0, TGAColor{10, 0, 0, 255});
    src.set(1, 0, TGAColor{20, 0, 0, 255});
    src.set(0, 1, TGAColor{30, 0, 0, 255});
    src.set(1, 1, TGAColor{40, 0, 0, 255});

    MipmapChain chain(src);
    CHECK(chain.level_count() == 3); // 4x4 -> 2x2 -> 1x1 (level 0 included)
    CHECK(chain.level(0).width() == 4 && chain.level(0).height() == 4);
    CHECK(chain.level(1).width() == 2 && chain.level(1).height() == 2);
    CHECK(chain.level(2).width() == 1 && chain.level(2).height() == 1);
    // Box average of [10,20,30,40] = 100/4 = 25.
    CHECK(chain.level(1).get(0, 0)[0] == 25);

    // Truncating integer average for a non-divisible block: [1,2,3,4] -> 10/4 = 2.
    TGAImage tiny(2, 2, TGAImage::RGB, TGAColor{0, 0, 0, 255});
    tiny.set(0, 0, TGAColor{1, 0, 0, 255});
    tiny.set(1, 0, TGAColor{2, 0, 0, 255});
    tiny.set(0, 1, TGAColor{3, 0, 0, 255});
    tiny.set(1, 1, TGAColor{4, 0, 0, 255});
    MipmapChain tinyChain(tiny);
    CHECK(tinyChain.level_count() == 2);
    CHECK(tinyChain.level(1).get(0, 0)[0] == 2);

    // A uniform block survives downsampling exactly.
    TGAImage uniform(8, 4, TGAImage::RGB, TGAColor{7, 9, 11, 255});
    MipmapChain uchain(uniform);
    CHECK(uchain.level(1).get(0, 0)[0] == 7);
    CHECK(uchain.level(1).get(1, 0)[1] == 9);
    CHECK(uchain.level(1).get(0, 1)[2] == 11);

    // Empty source -> empty chain, sampler returns zero colour safely.
    MipmapChain emptyChain(TGAImage{});
    CHECK(emptyChain.level_count() == 0);
    CHECK(sample_mip(emptyChain, 0.5, 0.5, 0.0)[0] == 0);
}

TEST(test_mip_level_selection_thresholds) {
    // Footprint -> LOD reference hand values.
    CHECK_NEAR(mip_lod_from_footprint(1.0), 0.0, 1e-15);
    CHECK_NEAR(mip_lod_from_footprint(2.0), 1.0, 1e-15);
    CHECK_NEAR(mip_lod_from_footprint(4.0), 2.0, 1e-15);
    CHECK_NEAR(mip_lod_from_footprint(8.0), 3.0, 1e-15);
    CHECK_NEAR(mip_lod_from_footprint(0.25), 0.0, 1e-15); // clamped to 1 texel

    // Exact cross-level boundaries select the higher level at integer LOD;
    // just below a boundary stays on the lower level (floor rule).
    CHECK(select_mip_level(0.0, 5) == 0);
    CHECK(select_mip_level(0.999999, 5) == 0);
    CHECK(select_mip_level(1.0, 5) == 1);   // exactly on the level-1 boundary
    CHECK(select_mip_level(1.999999, 5) == 1);
    CHECK(select_mip_level(2.0, 5) == 2);   // exactly on the level-2 boundary
    CHECK(select_mip_level(100.0, 5) == 5); // clamp to coarsest available
    CHECK(select_mip_level(-3.0, 5) == 0);  // negative LOD -> level 0
    CHECK(select_mip_level(1.0, 0) == 0);   // single-level chain
    CHECK(select_mip_level(std::numeric_limits<double>::infinity(), 5) == 5);
    CHECK(select_mip_level(std::nan(""), 5) == 0);

    // Derivative-driven selection on a 4x2 texture:
    // dU/dx = 0.25 -> |dU/dx|*W = 1.0 -> lod 0 -> level 0.
    CHECK(select_mip_level_from_derivatives(0.25, 0, 0, 0, 4, 2, 3) == 0);
    // dU/dx = 0.5 -> footprint 2 -> lod 1 -> level 1 (crosses mip boundary).
    CHECK(select_mip_level_from_derivatives(0.5, 0, 0, 0, 4, 2, 3) == 1);
    // dV/dy = 1.0 with H=2 -> footprint 2 -> level 1.
    CHECK(select_mip_level_from_derivatives(0, 0, 0, 1.0, 4, 2, 3) == 1);
    // Large derivative clamps to the chain's max level.
    CHECK(select_mip_level_from_derivatives(100.0, 100.0, 100.0, 100.0, 4, 2, 2) == 2);

    // Two "triangles" reporting the same screen-space footprint must choose
    // the same mip level (no selection-order/discontinuity discrepancy).
    // Footprint: max(0.5*8=4, 0.1*8=0.8, 0.1*4=0.4, 0.5*4=2) = 4 -> lod 2.
    const int l1 = select_mip_level_from_derivatives(0.5, 0.1, 0.1, 0.5, 8, 4, 4);
    const int l2 = select_mip_level_from_derivatives(0.5, 0.1, 0.1, 0.5, 8, 4, 4);
    CHECK(l1 == l2);
    CHECK(l1 == 2);
}

TEST(test_mip_sampling_uses_selected_level_and_wraps) {
    TGAImage src(4, 4, TGAImage::RGB, TGAColor{0, 0, 0, 255});
    for (int y = 0; y < 4; ++y)
        for (int x = 0; x < 4; ++x)
            src.set(x, y, TGAColor{static_cast<std::uint8_t>(10 + x * 10 + y), 0, 0, 255});
    MipmapChain chain(src); // levels: 4x4, 2x2, 1x1

    // lod=1 selects the 2x2 level; uv=(0,0) reads its texel (0,0).
    CHECK(sample_mip(chain, 0.0, 0.0, 1.0)[0] == chain.level(1).get(0, 0)[0]);
    // Exact boundary u=1 wraps on the selected 2x2 level to column 0.
    CHECK(sample_mip(chain, 1.0, 0.0, 1.0)[0] == chain.level(1).get(0, 0)[0]);
    // Negative u=-0.25 on width 2 -> fract .75 -> index 1.
    CHECK(sample_mip(chain, -0.25, 0.0, 1.0)[0] == chain.level(1).get(1, 0)[0]);
    // lod beyond the chain clamps to the 1x1 coarsest level and still wraps.
    CHECK(sample_mip(chain, 3.0, -3.0, 9.0)[0] == chain.level(2).get(0, 0)[0]);
}

// ---- 7. Real asset integration: Model + Phong-style chain + rasterize ------

TEST(test_integration_floor_model_pipeline) {
    std::ifstream probe("obj/floor.obj");
    if (!probe.good()) {
        std::printf("    SKIP obj/floor.obj not present (cwd must be repo root)\n");
        return;
    }

    lookat(vec3{-1, 0, 2}, vec3{0, 0, 0}, vec3{0, 1, 0});
    init_perspective(std::sqrt(5.0));
    constexpr int S = 256;
    init_viewport(0, 0, S, S);
    init_zbuffer(S, S);

    Model model("obj/floor.obj");
    CHECK(model.nfaces() == 2);

    TGAImage fb(S, S, TGAImage::RGB, TGAColor{255, 0, 255, 255}); // magenta sentinel
    struct FloorShader : IShader {
        const Model *model = nullptr;
        vec2 uv[3];
        std::pair<bool, TGAColor> fragment(const vec3 bar) const override {
            const vec2 u = perspective_interpolate_uv(uv, bar);
            return {false, sample2D(model->diffuse(), u)};
        }
    } shader;
    shader.model = &model;

    for (int f = 0; f < model.nfaces(); ++f) {
        Triangle clip = {};
        for (int v = 0; v < 3; ++v) {
            const vec4 world = model.vert(f, v);
            const vec4 view = ModelView * world;
            clip[v] = Perspective * view;
            shader.uv[v] = model.uv(f, v);
        }
        rasterize(clip, shader, fb);
    }

    int covered = 0;
    int black = 0;
    for (int y = 0; y < S; ++y)
        for (int x = 0; x < S; ++x) {
            const TGAColor c = fb.get(x, y);
            const bool sentinel = (c[0] == 255 && c[1] == 0 && c[2] == 255);
            if (!sentinel) ++covered;
            if (c[0] == 0 && c[1] == 0 && c[2] == 0) ++black;
        }
    CHECK(covered > 1000);   // the floor triangle pair must rasterize
    CHECK(black == 0);        // wrapped sampling never produces OOB black
}

TEST(test_mip_chain_from_real_floor_texture) {
    std::ifstream probe("obj/floor_diffuse.tga", std::ios::binary);
    if (!probe.good()) {
        std::printf("    SKIP obj/floor_diffuse.tga not present\n");
        return;
    }
    TGAImage tex;
    CHECK(tex.read_tga_file("obj/floor_diffuse.tga"));
    CHECK(tex.width() == 600 && tex.height() == 600);
    MipmapChain chain(tex);
    // 600 -> 300 -> 150 -> 75 -> 38 -> 19 -> 10 -> 5 -> 3 -> 2 -> 1 = 11 levels
    CHECK(chain.level_count() == 11);
    CHECK(chain.level(0).width() == 600);
    CHECK(chain.level(1).width() == 300);
    CHECK(chain.level(10).width() == 1 && chain.level(10).height() == 1);
}

int main() {
    std::printf("texture/rasterizer behaviour tests: %zu cases\n", g_tests.size());
    for (const auto &t : g_tests) {
        std::printf("[RUN] %s\n", t.name);
        t.fn();
    }
    std::printf("\n==== %d checks, %d failures ====\n", g_checks, g_failures);
    return g_failures == 0 ? 0 : 1;
}
