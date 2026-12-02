// Behavior coverage for depth-buffer quantization and the unified equal-depth
// rule.  No third-party framework: a small assert harness with a `--trace`
// mode used by tests/check_flags.sh to prove identical decisions across
// compilers and optimization/fast-math options.
//
// Covered categories (per the task acceptance criteria):
//   1. min/max depth endpoints and out-of-range / non-finite clamping
//   2. monotonic quantization and stable canonical boundaries
//   3. adjacent quantization buckets (ordering and buffer retention)
//   4. exact equality and same-bucket equality with an explicit policy
//   5. floating-point rounding boundaries and expression-order independence
//   6. the full rasterize() call chain (real triangles + shaders + zbuffer mirror)
//   7. bit-for-bit compatibility of the legacy exact path with the old predicate

#include "our_gl.h"

#include <bit>
#include <cmath>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <initializer_list>
#include <iostream>
#include <limits>
#include <string>
#include <vector>

extern std::vector<double> zbuffer; // legacy compatibility surface from our_gl.cpp

namespace {

int g_checks = 0;
int g_failures = 0;
std::string g_current_group;

void report_failure(const char *file, int line, const std::string &msg) {
    ++g_failures;
    std::printf("  FAIL [%s] %s:%d: %s\n", g_current_group.c_str(), file, line, msg.c_str());
}

#define CHECK(cond)                                                                              \
    do {                                                                                         \
        ++g_checks;                                                                              \
        if (!(cond)) report_failure(__FILE__, __LINE__, std::string("CHECK failed: ") + #cond);  \
    } while (0)

#define CHECK_EQ(a, b)                                                                          \
    do {                                                                                         \
        ++g_checks;                                                                              \
        auto _va = (a);                                                                         \
        auto _vb = (b);                                                                         \
        if (!(_va == _vb)) {                                                                     \
            char _buf[256];                                                                      \
            std::snprintf(_buf, sizeof(_buf), "CHECK_EQ failed: %s == %s", #a, #b);              \
            report_failure(__FILE__, __LINE__, _buf);                                            \
        }                                                                                        \
    } while (0)

void group(const char *name) {
    g_current_group = name;
    std::printf("== %s ==\n", name);
}

std::uint64_t bits_of(const double v) { return std::bit_cast<std::uint64_t>(v); }

// Bit-exact comparison for stored depths, with the single exception of signed
// zero: a caller compiled with -ffast-math (-fno-signed-zeros) may keep a
// reference variable's -0.0 as +0.0, while the depth rule itself treats the
// two as equal (IEEE comparisons).  The library preserves whatever bits it is
// given; this helper only relaxes the harness-side reference comparison.
bool same_stored_bits(const double a, const double b) {
    return bits_of(a) == bits_of(b) || (a == 0.0 && b == 0.0);
}

std::string hex_bits(const double v) {
    char buf[32];
    std::snprintf(buf, sizeof(buf), "%016llx", static_cast<unsigned long long>(bits_of(v)));
    return buf;
}

// Deterministic LCG so sweep data is identical in every build.
struct Lcg {
    std::uint64_t state = 0x123456789abcdef0ULL;
    double next_unit() { // [0, 1)
        state = state * 6364136223846793005ULL + 144269504088809373ULL;
        return static_cast<double>(state >> 11) * (1.0 / 9007199254740992.0);
    }
};

const TGAColor BG    = {177, 195, 209, 255}; // BGRA
const TGAColor RED   = {  0,   0, 255, 255};
const TGAColor GREEN = {  0, 255,   0, 255};
const TGAColor BLUE  = {255,   0,   0, 255};

bool color_is(const TGAColor &c, const TGAColor &expected) {
    // Compare the BGR channels; RGB framebuffers store only 3 bytes and leave
    // the alpha slot at its default zero.
    return c.bgra[0] == expected.bgra[0] && c.bgra[1] == expected.bgra[1] &&
           c.bgra[2] == expected.bgra[2];
}

// ---------------------------------------------------------------------------
// 1. Configuration and the legacy exact path
// ---------------------------------------------------------------------------

void test_config_and_legacy_identity() {
    group("config / legacy exact identity");

    DepthConfig exact = DepthConfig::exact();
    CHECK(!exact.quantized());
    CHECK(exact.valid());
    CHECK_EQ(exact.equal_policy, DepthEqualPolicy::KeepFirst);

    DepthConfig q = DepthConfig::buckets(4, 0.0, 1.0);
    CHECK(q.quantized());
    CHECK(q.valid());
    CHECK(!DepthConfig::buckets(1, 0.0, 1.0).valid());       // need >= 2 buckets
    CHECK(!DepthConfig::buckets(4, 1.0, 0.0).valid());       // empty range
    CHECK(!DepthConfig::buckets(4, std::nan(""), 1.0).valid());

    DepthConfig b16 = DepthConfig::bit_depth(16, -1.0, 2.0);
    CHECK_EQ(b16.levels, std::uint64_t{1} << 16);
    CHECK(b16.valid());

    // With quantization disabled the quantizer is the identity and comparison
    // is plain IEEE ordering (bit-exact equality).
    const double probes[] = {-1000.0, -0.57740550818965408, 0.0, 0.3, 0.5, 1.5826134521056006, 2.0};
    for (double z : probes) {
        CHECK(bits_of(depth_quantize(z, exact)) == bits_of(z));
        CHECK_EQ(depth_compare(z, z, exact), 0);
    }
    CHECK_EQ(depth_compare(0.6, 0.4, exact), 1);
    CHECK_EQ(depth_compare(0.4, 0.6, exact), -1);
    CHECK(!depth_equal(0.1 + 0.2, 0.3, exact)); // distinct doubles in exact mode
    CHECK(depth_equal(0.3, 0.3, exact));
}

// ---------------------------------------------------------------------------
// 2. Min / max depth, clamping and endpoint buckets
// ---------------------------------------------------------------------------

void test_min_max_and_clamping() {
    group("min/max depth and clamping");

    const DepthConfig cfg = DepthConfig::buckets(7, -0.7, 1.3); // span 2.0, step ~0.2857
    CHECK(cfg.valid());

    CHECK_EQ(depth_bucket_index(cfg.min_depth, cfg), 0);
    CHECK_EQ(depth_bucket_index(cfg.max_depth, cfg), 6);
    CHECK_EQ(depth_bucket_index(cfg.min_depth - 1.0, cfg), 0);
    CHECK_EQ(depth_bucket_index(cfg.max_depth + 1.0, cfg), 6);
    CHECK_EQ(depth_bucket_index(-std::numeric_limits<double>::infinity(), cfg), 0);
    CHECK_EQ(depth_bucket_index(+std::numeric_limits<double>::infinity(), cfg), 6);
    CHECK_EQ(depth_bucket_index(std::numeric_limits<double>::quiet_NaN(), cfg), 0);

    // Canonical boundaries: b_0 == min, b_L == max exactly, and every boundary
    // is assigned to its own bucket (stable boundary rule).
    for (std::int64_t k = 0; k <= static_cast<std::int64_t>(cfg.levels); ++k) {
        const double b = depth_grid_boundary(k, cfg);
        if (k == 0) CHECK(bits_of(b) == bits_of(cfg.min_depth));
        if (k == static_cast<std::int64_t>(cfg.levels))
            CHECK(bits_of(b) == bits_of(cfg.max_depth));
        if (k < static_cast<std::int64_t>(cfg.levels))
            CHECK_EQ(depth_bucket_index(b, cfg), k);
        if (k > 0) {
            const double prev = depth_grid_boundary(k - 1, cfg);
            CHECK(b >= prev); // boundaries are ordered (monotone grid)
        }
    }

    // The quantized representative of the endpoint buckets is the canonical edge.
    CHECK(bits_of(depth_quantize(cfg.min_depth, cfg)) ==
          bits_of(depth_grid_boundary(0, cfg)));
    CHECK_EQ(depth_bucket_index(depth_quantize(cfg.max_depth, cfg), cfg), 6);

    // DepthBuffer empty cells must never collide with the min bucket: the very
    // first fragment at exactly min_depth is accepted.
    DepthBuffer buf(4, 4, cfg);
    CHECK(buf.bucket_at(0, 0) == -1);
    CHECK(buf.test_and_set(0, 0, cfg.min_depth));
    CHECK_EQ(buf.bucket_at(0, 0), 0);
    CHECK(buf.test_and_set(1, 1, cfg.max_depth));
    CHECK_EQ(buf.bucket_at(1, 1), 6);
}

// ---------------------------------------------------------------------------
// 3. Monotonicity over a dense sweep
// ---------------------------------------------------------------------------

void test_monotonic_quantization() {
    group("monotonic quantization");

    const DepthConfig configs[] = {
        DepthConfig::buckets(2, 0.0, 1.0),
        DepthConfig::buckets(4, 0.0, 1.0),
        DepthConfig::buckets(16, -1.0, 1.0),
        DepthConfig::buckets(256, -0.57740550818965408, 1.5826134521056006),
        DepthConfig::buckets(100, 1000.0, 1001.0),
    };
    for (const DepthConfig &cfg : configs) {
        const int64_t L = static_cast<int64_t>(cfg.levels);
        // Ordered sweep: t increases monotonically, so codes and canonical
        // depths must be non-decreasing at every step.
        int64_t prev_code = -1;
        double prev_q = -std::numeric_limits<double>::infinity();
        constexpr int N = 200000;
        for (int i = 0; i <= N; ++i) {
            const double t = static_cast<double>(i) / static_cast<double>(N);
            const double z = cfg.min_depth + (cfg.max_depth - cfg.min_depth) * t;
            const int64_t code = depth_bucket_index(z, cfg);
            CHECK(code >= 0 && code < L);
            CHECK(code >= prev_code); // codes never decrease
            const double q = depth_quantize(z, cfg);
            CHECK(q >= prev_q);       // canonical depths never decrease
            prev_code = code;
            prev_q = q;
        }
        // Random points must stay in range and agree with the three-way compare.
        Lcg rng;
        for (int i = 0; i < 50000; ++i) {
            const double z = cfg.min_depth + (cfg.max_depth - cfg.min_depth) * rng.next_unit();
            const int64_t code = depth_bucket_index(z, cfg);
            CHECK(code >= 0 && code < L);
            CHECK_EQ(depth_compare(z, depth_grid_boundary(code, cfg), cfg), 0);
        }
        // Every bucket must be reachable and its canonical representative must
        // round-trip through the bucket mapping.
        for (int64_t k = 0; k < L; ++k) {
            const double rep = depth_grid_boundary(k, cfg);
            CHECK_EQ(depth_bucket_index(rep, cfg), k);
        }
    }
}

// ---------------------------------------------------------------------------
// 4. Adjacent buckets order strictly
// ---------------------------------------------------------------------------

void test_adjacent_buckets() {
    group("adjacent quantization buckets");

    const DepthConfig cfg = DepthConfig::buckets(8, 0.0, 1.0);
    for (std::int64_t k = 0; k < static_cast<std::int64_t>(cfg.levels) - 1; ++k) {
        const double lower_edge = depth_grid_boundary(k, cfg);       // bucket k
        const double upper_edge = depth_grid_boundary(k + 1, cfg);   // bucket k+1 (its lower edge)
        CHECK_EQ(depth_bucket_index(lower_edge, cfg), k);
        CHECK_EQ(depth_bucket_index(upper_edge, cfg), k + 1);
        CHECK_EQ(depth_compare(upper_edge, lower_edge, cfg), 1);
        CHECK_EQ(depth_compare(lower_edge, upper_edge, cfg), -1);
        CHECK(!depth_equal(upper_edge, lower_edge, cfg));

        DepthBuffer buf(1, 1, cfg);
        CHECK(buf.test_and_set(0, 0, lower_edge));
        CHECK_EQ(buf.bucket_at(0, 0), k);
        // A fragment in the next (closer) bucket replaces the farther one.
        CHECK(buf.passes(0, 0, upper_edge));
        CHECK(buf.test_and_set(0, 0, upper_edge));
        CHECK_EQ(buf.bucket_at(0, 0), k + 1);
        // The farther bucket can never replace the closer one.
        CHECK(!buf.passes(0, 0, lower_edge));
        CHECK(!buf.test_and_set(0, 0, lower_edge));
        CHECK_EQ(buf.bucket_at(0, 0), k + 1);

        // Two distinct raw depths inside the same bucket are equal under the
        // quantized rule.
        const double mid = (depth_grid_boundary(k, cfg) + depth_grid_boundary(k + 1, cfg)) * 0.5;
        CHECK_EQ(depth_bucket_index(mid, cfg), k);
        CHECK(depth_equal(lower_edge, mid, cfg));
    }
}

// ---------------------------------------------------------------------------
// 5. Exact equality and the explicit same-depth retention policy
// ---------------------------------------------------------------------------

void test_exact_equality_policy() {
    group("exact equality / same-bucket retention policy");

    // Bit-exact equal depths compare equal in both modes.
    const DepthConfig exact = DepthConfig::exact();
    const double z = 0.4242424242424242;
    CHECK(depth_equal(z, z, exact));
    CHECK(depth_equal(z, z, DepthConfig::buckets(16, 0.0, 1.0)));
    // Signed zeros are equal under the IEEE comparison rule used by the buffer.
    CHECK(depth_equal(-0.0, +0.0, exact));
    CHECK_EQ(depth_compare(-0.0, +0.0, exact), 0);

    // KeepFirst (the historical rule): equal fragment is rejected.
    {
        DepthBuffer buf(2, 2, DepthConfig::buckets(4, 0.0, 1.0, DepthEqualPolicy::KeepFirst));
        CHECK(buf.test_and_set(0, 0, 0.10)); // bucket 0
        CHECK(!buf.test_and_set(0, 0, 0.20)); // same bucket (0.20 < 0.25)
        CHECK_EQ(buf.bucket_at(0, 0), 0);
        CHECK_EQ(buf.depth_at(0, 0), depth_grid_boundary(0, buf.config()));
        // Exact same double is also rejected on the second write.
        CHECK(buf.test_and_set(1, 1, 0.5)); // empty cell: first fragment accepted (bucket 2)
        CHECK(!buf.test_and_set(1, 1, 0.5));
        CHECK_EQ(buf.bucket_at(1, 1), 2);
    }

    // KeepLast: an equal-bucket fragment is accepted and replaces the cell.
    {
        DepthBuffer buf(2, 2, DepthConfig::buckets(4, 0.0, 1.0, DepthEqualPolicy::KeepLast));
        CHECK(buf.test_and_set(0, 0, 0.10));
        CHECK(buf.test_and_set(0, 0, 0.20)); // same bucket -> later wins
        CHECK_EQ(buf.bucket_at(0, 0), 0);    // code unchanged, stored canonical same
        CHECK(buf.passes(0, 0, 0.20));       // equal always passes under KeepLast
        // A clearly farther bucket is still rejected even under KeepLast.
        CHECK(buf.test_and_set(1, 1, 0.80)); // bucket 3
        CHECK_EQ(buf.bucket_at(1, 1), 3);
        CHECK(!buf.passes(1, 1, 0.0));        // bucket 0 is farther
        CHECK(!buf.test_and_set(1, 1, 0.10));
        CHECK_EQ(buf.bucket_at(1, 1), 3);
    }

    // Policy switch on the same buffer is honoured immediately.
    {
        DepthBuffer buf(1, 1, DepthConfig::buckets(4, 0.0, 1.0, DepthEqualPolicy::KeepFirst));
        CHECK(buf.test_and_set(0, 0, 0.1));
        CHECK(!buf.passes(0, 0, 0.2));
        buf.set_equal_policy(DepthEqualPolicy::KeepLast);
        CHECK(buf.passes(0, 0, 0.2));
        CHECK(buf.test_and_set(0, 0, 0.2));
    }

    // Legacy exact mode reproduces the historical `z <= stored` decision for
    // a long deterministic sequence (single cell, first-writer-wins).
    {
        DepthBuffer buf(1, 1, DepthConfig::exact(DepthEqualPolicy::KeepFirst));
        double stored = -1000.0;
        Lcg rng;
        const double edge_values[] = {-1000.0, -1000.0001, -1.0, -0.0, +0.0, 0.3, 0.3, 0.5, 1.0,
                                      1.5826134521056006, 2.0, std::numeric_limits<double>::max()};
        for (int i = 0; i < 300000; ++i) {
            const double z = i < static_cast<int>(sizeof(edge_values) / sizeof(edge_values[0]))
                                 ? edge_values[i]
                                 : rng.next_unit() * 4000.0 - 2000.0;
            const bool old_accept = !(z <= stored); // original rasterize predicate
            const bool new_accept = buf.test_and_set(0, 0, z);
            CHECK_EQ(new_accept, old_accept);
            if (old_accept) stored = z;
            CHECK(same_stored_bits(buf.depth_at(0, 0), stored));
        }
    }
}

// ---------------------------------------------------------------------------
// 6. Floating-point rounding boundaries and expression-order independence
// ---------------------------------------------------------------------------

void test_rounding_boundaries() {
    group("floating-point rounding boundaries");

    // The classic decimal 0.3 split across the canonical 10-bucket grid:
    //   step = 0.1 (double 0.1000000000000000055...)
    //   boundary(3) = 3*step + 0  ==  0.1 + 0.2 (double 0.30000000000000004)
    //   literal 0.3                ==  0.29999999999999999 (one ULP below)
    // The stable half-open rule assigns them to adjacent buckets 2 and 3.
    const DepthConfig cfg10 = DepthConfig::buckets(10, 0.0, 1.0);
    const double canonical_b3 = depth_grid_boundary(3, cfg10);
    CHECK(canonical_b3 == 0.1 + 0.2);
    CHECK(bits_of(canonical_b3) == bits_of(0.1 + 0.2));
    CHECK_EQ(depth_bucket_index(0.3, cfg10), 2);
    CHECK_EQ(depth_bucket_index(0.1 + 0.2, cfg10), 3);
    CHECK_EQ(depth_bucket_index(canonical_b3, cfg10), 3);

    // nextafter neighbours of a boundary stay on the expected sides.
    const double below = std::nextafter(canonical_b3, -std::numeric_limits<double>::infinity());
    const double above = std::nextafter(canonical_b3, +std::numeric_limits<double>::infinity());
    CHECK(below < canonical_b3 && above > canonical_b3);
    CHECK_EQ(depth_bucket_index(below, cfg10), 2);
    CHECK_EQ(depth_bucket_index(above, cfg10), 3);

    // Boundaries built via different arithmetic orders must resolve through the
    // same canonical rule; record the codes for the cross-flag trace as well.
    const struct Range { double mn, mx; int levels; const char *id; } ranges[] = {
        {0.0, 1.0, 3, "unit3"},
        {-1.0, 1.0, 5, "sym5"},
        {0.0, 10.0, 7, "ten7"},
        {-0.7, 1.3, 7, "realish7"},
        {-0.57740550818965408, 1.5826134521056006, 13, "scene13"},
        {1000.0, 1001.0, 8, "offset8"},
        {-1000.0, -999.0, 8, "negoffset8"},
    };
    for (const auto &r : ranges) {
        DepthConfig cfg = DepthConfig::buckets(static_cast<std::uint64_t>(r.levels), r.mn, r.mx);
        const double span = r.mx - r.mn;
        for (int k = 1; k < r.levels; ++k) {
            const double e1 = depth_grid_boundary(k, cfg);                 // canonical order
            const double e2 = (r.mn * r.levels + static_cast<double>(k) * span) / r.levels;
            const double e3 = r.mn + span * (static_cast<double>(k) / r.levels);
            const double e4 = r.mn * (1.0 - static_cast<double>(k) / r.levels) +
                              r.mx * (static_cast<double>(k) / r.levels);
            const int64_t c1 = depth_bucket_index(e1, cfg);
            const int64_t c2 = depth_bucket_index(e2, cfg);
            const int64_t c3 = depth_bucket_index(e3, cfg);
            const int64_t c4 = depth_bucket_index(e4, cfg);
            // Canonical boundary is always stable.
            CHECK_EQ(c1, k);
            // Every expression-order variant must be monotone with its bit
            // value: compare() must agree with the bucket-code ordering.
            for (double e : {e2, e3, e4}) {
                const int64_t ce = depth_bucket_index(e, cfg);
                CHECK_EQ(depth_compare(e, e1, cfg), (ce > c1 ? 1 : ce < c1 ? -1 : 0));
                // Retention outcome for the pair is determined solely by codes
                // and policy, never by the expression order.
                for (DepthEqualPolicy pol : {DepthEqualPolicy::KeepFirst, DepthEqualPolicy::KeepLast}) {
                    DepthBuffer a(1, 1, DepthConfig::buckets(cfg.levels, cfg.min_depth, cfg.max_depth, pol));
                    DepthBuffer b(1, 1, DepthConfig::buckets(cfg.levels, cfg.min_depth, cfg.max_depth, pol));
                    a.test_and_set(0, 0, e);
                    const bool a_accept_e1 = a.test_and_set(0, 0, e1);
                    b.test_and_set(0, 0, e1);
                    const bool b_accept_e = b.test_and_set(0, 0, e);
                    // The final code is the max code; equal codes follow policy.
                    const int64_t final_a = a.bucket_at(0, 0);
                    const int64_t final_b = b.bucket_at(0, 0);
                    const int64_t expect = std::max(ce, c1);
                    CHECK_EQ(final_a, expect);
                    CHECK_EQ(final_b, expect);
                    if (ce == c1) {
                        CHECK_EQ(a_accept_e1, pol == DepthEqualPolicy::KeepLast); // e1 after e
                        CHECK_EQ(b_accept_e, pol == DepthEqualPolicy::KeepLast);   // e after e1
                    } else {
                        CHECK(a_accept_e1 == (c1 > ce));
                        CHECK(b_accept_e == (ce > c1));
                    }
                }
            }
            (void)c2; (void)c3; (void)c4;
        }
    }
}

// ---------------------------------------------------------------------------
// 7. Rasterize() call-chain integration through the real pipeline
// ---------------------------------------------------------------------------

void make_fullscreen_triangle(const double depth, Triangle &t) {
    auto v = [depth](const double nx, const double ny) -> vec4 {
        return vec4{nx, ny, depth, 1.0}; // clip == ndc (w = 1)
    };
    // With init_viewport(0,0,16,16): screen = 8*(ndc + 1).  The triangle
    // (-2,-2),(2,-2),(-2,2) covers the whole 16x16 target; pixel (0,0) is its
    // centroid with barycentrics ~= (1/3,1/3,1/3), so the interpolated depth is
    // the shared vertex depth (identical bit pattern for identical depths).
    t[0] = v(-2.0, -2.0);
    t[1] = v( 2.0, -2.0);
    t[2] = v(-2.0,  2.0);
}

struct ConstantShader : IShader {
    TGAColor color;
    bool discard = false;
    explicit ConstantShader(const TGAColor c, const bool d = false) : color(c), discard(d) {}
    std::pair<bool, TGAColor> fragment(const vec3) const override { return {discard, color}; }
};

struct RasterScene {
    static constexpr int W = 16, H = 16;
    TGAImage fb;
    explicit RasterScene(const DepthConfig &cfg) : fb(W, H, TGAImage::RGB, BG) {
        init_viewport(0, 0, W, H);
        set_depth_config(cfg);
        init_zbuffer(W, H);
    }
    void draw(const double depth, const TGAColor &color, const bool discard = false) {
        ConstantShader shader(color, discard);
        Triangle t;
        make_fullscreen_triangle(depth, t);
        rasterize(t, shader, fb);
    }
    TGAColor pixel(const int x = 0, const int y = 0) const { return fb.get(x, y); }
    bool mirror_in_sync(const int x = 0, const int y = 0) const {
        const double mirror = zbuffer[static_cast<std::size_t>(x) + static_cast<std::size_t>(y) * W];
        return bits_of(mirror) == bits_of(depth_buffer().depth_at(x, y));
    }
};

void test_rasterize_call_chain() {
    group("rasterize() call chain integration");

    // Sanity: a single triangle paints the probe pixel and syncs the mirror.
    {
        RasterScene scene(DepthConfig::exact());
        scene.draw(0.5, RED);
        CHECK(color_is(scene.pixel(), RED));
        CHECK(color_is(scene.pixel(1, 1), RED));
        CHECK(color_is(scene.pixel(4, 4), RED));
        CHECK(scene.mirror_in_sync());
        CHECK(depth_buffer().bucket_at(0, 0) == -1); // exact mode has no codes
        CHECK(depth_buffer().depth_at(0, 0) > -100.0);
    }

    // Legacy exact path: equal depth -> first fragment (red) survives, exactly
    // the original `z <= zbuffer` rule.
    {
        RasterScene scene(DepthConfig::exact(DepthEqualPolicy::KeepFirst));
        scene.draw(0.5, RED);
        scene.draw(0.5, BLUE); // identical interpolated depth
        CHECK(color_is(scene.pixel(), RED));
        CHECK(scene.mirror_in_sync());
    }

    // Legacy exact path: nearer (larger z) later fragment wins; farther later
    // fragment loses.
    {
        RasterScene scene(DepthConfig::exact());
        scene.draw(0.4, RED);
        scene.draw(0.6, BLUE);
        CHECK(color_is(scene.pixel(), BLUE));
    }
    {
        RasterScene scene(DepthConfig::exact());
        scene.draw(0.6, RED);
        scene.draw(0.4, BLUE);
        CHECK(color_is(scene.pixel(), RED));
    }

    // Quantized same-bucket equality with explicit policies through the chain.
    // L=4 over [0,1]: depths 0.10 and 0.20 are both bucket 0 (edge at 0.25).
    {
        RasterScene scene(DepthConfig::buckets(4, 0.0, 1.0, DepthEqualPolicy::KeepFirst));
        scene.draw(0.10, RED);
        scene.draw(0.20, BLUE);
        CHECK(color_is(scene.pixel(), RED)); // first same-bucket fragment retained
        CHECK_EQ(depth_buffer().bucket_at(0, 0), 0);
        CHECK(scene.mirror_in_sync());
    }
    {
        RasterScene scene(DepthConfig::buckets(4, 0.0, 1.0, DepthEqualPolicy::KeepLast));
        scene.draw(0.10, RED);
        scene.draw(0.20, BLUE);
        CHECK(color_is(scene.pixel(), BLUE)); // explicit last-wins tie policy
        CHECK_EQ(depth_buffer().bucket_at(0, 0), 0);
        CHECK(scene.mirror_in_sync());
    }

    // Adjacent buckets through the chain: bucket 0 (0.10) vs bucket 2 (0.60,
    // edges .25/.5/.75).  The nearer bucket wins regardless of draw order.
    {
        RasterScene scene(DepthConfig::buckets(4, 0.0, 1.0, DepthEqualPolicy::KeepFirst));
        scene.draw(0.10, RED);  // bucket 0
        scene.draw(0.60, BLUE); // bucket 2 (closer)
        CHECK(color_is(scene.pixel(), BLUE));
        CHECK_EQ(depth_buffer().bucket_at(0, 0), 2);
    }
    {
        RasterScene scene(DepthConfig::buckets(4, 0.0, 1.0, DepthEqualPolicy::KeepFirst));
        scene.draw(0.60, RED);  // bucket 2 first
        scene.draw(0.10, BLUE); // bucket 0 later, farther
        CHECK(color_is(scene.pixel(), RED));
        CHECK_EQ(depth_buffer().bucket_at(0, 0), 2);
    }

    // Floating rounding boundary through the chain: literal 0.3 -> bucket 2,
    // 0.1+0.2 -> canonical boundary bucket 3.  Code ordering decides.
    {
        RasterScene scene(DepthConfig::buckets(10, 0.0, 1.0, DepthEqualPolicy::KeepFirst));
        scene.draw(0.3, RED);       // code 2 (farther)
        scene.draw(0.1 + 0.2, BLUE); // code 3 (closer)
        CHECK_EQ(depth_buffer().bucket_at(0, 0), 3);
        CHECK(color_is(scene.pixel(), BLUE));
    }
    {
        RasterScene scene(DepthConfig::buckets(10, 0.0, 1.0, DepthEqualPolicy::KeepFirst));
        scene.draw(0.1 + 0.2, RED); // code 3 first
        scene.draw(0.3, BLUE);       // code 2 later, rejected
        CHECK_EQ(depth_buffer().bucket_at(0, 0), 3);
        CHECK(color_is(scene.pixel(), RED));
    }

    // Shader discard must leave both the framebuffer and depth buffer untouched
    // (depth test runs before the shader; commit happens only after no discard).
    {
        RasterScene scene(DepthConfig::buckets(8, 0.0, 1.0));
        scene.draw(0.5, RED, /*discard=*/true);
        CHECK(color_is(scene.pixel(), BG));
        CHECK_EQ(depth_buffer().bucket_at(0, 0), -1); // nothing committed
        CHECK(bits_of(zbuffer[0]) == bits_of(depth_detail::kLegacyClearDepth));
        scene.draw(0.5, GREEN);
        CHECK(color_is(scene.pixel(), GREEN));
        CHECK(depth_buffer().bucket_at(0, 0) >= 0);
    }

    // Different pixels keep independent cells under the OpenMP parallel loop.
    {
        RasterScene scene(DepthConfig::buckets(16, 0.0, 1.0));
        scene.draw(0.2, RED);
        scene.draw(0.8, BLUE); // same geometry, constant vertex depths -> code ordering resolves every pixel
        // Sample points safely inside the fullscreen triangle (region x+y <= 16).
        for (int y = 0; y < RasterScene::H; y += 2)
            for (int x = 0; x < RasterScene::W; x += 2)
                if (x + y <= 12)
                    CHECK(color_is(scene.pixel(x, y), BLUE));
    }

    // Restore the default global configuration for any later code.
    set_depth_config(DepthConfig::exact());
    init_zbuffer(RasterScene::W, RasterScene::H);
}

// ---------------------------------------------------------------------------
// Deterministic trace for cross-compiler / cross-flag comparison
// ---------------------------------------------------------------------------

void run_trace(std::ostream &out) {
    out << "# depth quantization trace v1\n";
    struct CfgDef { const char *id; DepthConfig cfg; };
    const CfgDef cfgs[] = {
        {"Q4_01_F", DepthConfig::buckets(4, 0.0, 1.0, DepthEqualPolicy::KeepFirst)},
        {"Q10_01_F", DepthConfig::buckets(10, 0.0, 1.0, DepthEqualPolicy::KeepFirst)},
        {"Q10_01_L", DepthConfig::buckets(10, 0.0, 1.0, DepthEqualPolicy::KeepLast)},
        {"Q8_1000",  DepthConfig::buckets(8, 1000.0, 1001.0)},
        {"Q13_scene", DepthConfig::buckets(13, -0.57740550818965408, 1.5826134521056006)},
        {"Q3_sym_L", DepthConfig::buckets(3, -1.0, 1.0, DepthEqualPolicy::KeepLast)},
        {"EXACT",    DepthConfig::exact()},
    };
    for (const CfgDef &cd : cfgs) {
        const DepthConfig &c = cd.cfg;
        out << "C " << cd.id << ' ' << hex_bits(c.min_depth) << ' ' << hex_bits(c.max_depth)
            << ' ' << c.levels << ' ' << static_cast<int>(c.equal_policy) << '\n';

        std::vector<double> values;
        values.push_back(c.min_depth);
        values.push_back(c.max_depth);
        values.push_back(c.min_depth - 1.0);
        values.push_back(c.max_depth + 1.0);
        values.push_back(-std::numeric_limits<double>::infinity());
        values.push_back(+std::numeric_limits<double>::infinity());
        values.push_back(std::numeric_limits<double>::quiet_NaN());
        if (c.quantized()) {
            // Every canonical boundary (computed by the flag-protected helper).
            for (std::int64_t k = 0; k <= static_cast<std::int64_t>(c.levels); ++k)
                values.push_back(depth_grid_boundary(k, c));
        } else {
            values.push_back(0.3);
            values.push_back(0.1 + 0.2);
        }
        // Deterministic sweep: the LCG is integer-only and the scaling is a
        // power-of-two multiply, so the probe bits are stable under all flags.
        Lcg rng;
        for (int i = 0; i < 64; ++i)
            values.push_back(c.min_depth + (c.max_depth - c.min_depth) * rng.next_unit());

        for (std::size_t i = 0; i < values.size(); ++i) {
            const double z = values[i];
            const std::int64_t code = depth_bucket_index(z, c);
            out << "B " << cd.id << ' ' << i << ' ' << hex_bits(z) << ' ' << code << ' '
                << hex_bits(depth_quantize(z, c)) << '\n';
        }

        // Pair retention trace over selected pairs and both submission orders.
        if (c.quantized()) {
            const double pairs[][2] = {
                {depth_grid_boundary(0, c), depth_grid_boundary(1, c)},
                {depth_grid_boundary(static_cast<int64_t>(c.levels) / 2, c),
                 depth_grid_boundary(static_cast<int64_t>(c.levels) / 2 + 1, c)},
                {0.3, 0.1 + 0.2},
            };
            for (const auto &p : pairs) {
                for (int order = 0; order < 2; ++order) {
                    const double first = order == 0 ? p[0] : p[1];
                    const double second = order == 0 ? p[1] : p[0];
                    DepthBuffer buf(1, 1, c);
                    buf.test_and_set(0, 0, first);
                    buf.test_and_set(0, 0, second);
                    out << "P " << cd.id << ' ' << hex_bits(p[0]) << ' ' << hex_bits(p[1]) << ' '
                        << order << ' ' << static_cast<int>(c.equal_policy) << ' '
                        << buf.bucket_at(0, 0) << ' ' << hex_bits(buf.depth_at(0, 0)) << '\n';
                }
            }
        }
    }
    out << "# trace end\n";
}

} // namespace

int main(int argc, char **argv) {
    if (argc >= 2 && std::string(argv[1]) == "--trace") {
        run_trace(std::cout);
        return 0;
    }

    test_config_and_legacy_identity();
    test_min_max_and_clamping();
    test_monotonic_quantization();
    test_adjacent_buckets();
    test_exact_equality_policy();
    test_rounding_boundaries();
    test_rasterize_call_chain();

    std::printf("\n==== depth tests: %d checks, %d failures ====\n", g_checks, g_failures);
    return g_failures == 0 ? 0 : 1;
}
