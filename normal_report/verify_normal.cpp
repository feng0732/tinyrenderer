// Reproducible numerical evidence for normal-transform-nonuniform-scale.md
// Build (from project root):
//   g++ -std=c++17 -O2 -Wall -I. normal_report/verify_normal.cpp our_gl.cpp tgaimage.cpp -o normal_report/verify_normal
// Run:
//   ./normal_report/verify_normal | tee normal_report/verify_output.txt
//
// This program links the project's OWN geometry.h mat/vec code and the REAL
// lookat / init_perspective / init_viewport from our_gl.cpp, so the printed
// numbers are produced by the same invert_transpose() / normalized() code
// used by main.cpp.

#include "../our_gl.h"
#include <cmath>
#include <iomanip>
#include <iostream>
#include <limits>
#include <string>

extern mat<4, 4> ModelView;   // defined in our_gl.cpp (also extern-declared in main.cpp:4)
extern mat<4, 4> Perspective; // defined in our_gl.cpp
extern mat<4, 4> Viewport;    // defined in our_gl.cpp

static const double SQRT2 = std::sqrt(2.0);
static const double SQRT3 = std::sqrt(3.0);
static const double SQRT5 = std::sqrt(5.0);
static const double SQRT6 = std::sqrt(6.0);

static vec4 n4(const vec3 &v) { return vec4{v.x, v.y, v.z, 0.0}; }

static void print_vec4(const std::string &name, const vec4 &v) {
    std::cout << "  " << name << " = (" << v[0] << ", " << v[1] << ", " << v[2]
              << ", w=" << v[3] << ")\n";
}

static void print_vec3(const std::string &name, const vec3 &v) {
    std::cout << "  " << name << " = (" << v[0] << ", " << v[1] << ", " << v[2] << ")\n";
}

// Exact replica of the shader's Darboux-frame construction (main.cpp:27-35),
// operating on 4-vec positions/vectors already in the destination space.
static vec4 shader_style_tangent_map(const vec4 &p0, const vec4 &p1, const vec4 &p2,
                                     const vec2 &uv0, const vec2 &uv1, const vec2 &uv2,
                                     const vec4 &geo_n, const vec4 &n_tan) {
    mat<2, 4> E = {p1 - p0, p2 - p0};
    mat<2, 2> U = {uv1 - uv0, uv2 - uv0};
    mat<2, 4> T = U.invert() * E;
    vec4 tn = normalized(T[0]);
    vec4 bn = normalized(T[1]);
    vec4 gn = normalized(geo_n);
    mat<4, 4> D = {tn, bn, gn, vec4{0, 0, 0, 1}};
    return normalized(D.transpose() * n_tan);
}

static double angle_deg(const vec3 &a, const vec3 &b) {
    double c = (a * b) / (norm(a) * norm(b));
    c = std::max(-1.0, std::min(1.0, c));
    return std::acos(c) * 180.0 / std::acos(-1.0);
}

// Screen-space ABC determinant exactly as rasterize() computes it (our_gl.cpp:28-32).
static double screen_abc_det(const mat<4, 4> &MVchain, const mat<4, 4> &Persp,
                             const mat<4, 4> &VP, const vec3 &p0, const vec3 &p1,
                             const vec3 &p2) {
    vec4 c0 = Persp * (MVchain * vec4{p0.x, p0.y, p0.z, 1.0});
    vec4 c1 = Persp * (MVchain * vec4{p1.x, p1.y, p1.z, 1.0});
    vec4 c2 = Persp * (MVchain * vec4{p2.x, p2.y, p2.z, 1.0});
    vec4 ndc0 = c0 / c0.w, ndc1 = c1 / c1.w, ndc2 = c2 / c2.w;
    vec2 s0 = (VP * ndc0).xy(), s1 = (VP * ndc1).xy(), s2 = (VP * ndc2).xy();
    mat<3, 3> ABC = {{{s0.x, s0.y, 1.}, {s1.x, s1.y, 1.}, {s2.x, s2.y, 1.}}};
    return ABC.det();
}

int main() {
    std::cout << std::setprecision(6) << std::fixed;

    // ------------------------------------------------------------------
    // 0. Current shipped pipeline: exact main.cpp camera setup.
    // ------------------------------------------------------------------
    std::cout << "=== 0. Current code path: lookat(eye=(-1,0,2), center=(0,0,0), up=(0,1,0)) ===\n";
    vec3 eye{-1, 0, 2}, center{0, 0, 0}, up{0, 1, 0};
    lookat(eye, center, up);
    init_perspective(norm(eye - center));
    init_viewport(800 / 16, 800 / 16, 800 * 7 / 8, 800 * 7 / 8);
    mat<4, 4> Persp = Perspective, VP = Viewport, View = ModelView;
    std::cout << "ModelView (the ONLY matrix the shipped shader uses for normals):\n" << ModelView;
    mat<4, 4> Ncur = ModelView.invert_transpose();
    std::cout << "ModelView.invert_transpose() (project code's normal matrix):\n" << Ncur;
    vec3 n_demo = vec3{1, -1, 1} / SQRT3;
    vec4 nraw_cur = Ncur * n4(n_demo);
    print_vec4("N * n (raw, NOT normalized in vertex shader, main.cpp:20)", nraw_cur);
    print_vec4("normalized(N*n) [4-component, as main.cpp:32/35 would do]", normalized(nraw_cur));

    std::cout << "\n--- 0b. Same camera but look-at target shifted to center=(1,0,0) (translation enters ModelView) ---\n";
    lookat(eye, vec3{1, 0, 0}, up);
    mat<4, 4> Noff = ModelView.invert_transpose();
    vec4 nraw_off = Noff * n4(n_demo);
    print_vec4("N_off * n, w component is the spurious homogeneous term", nraw_off);
    print_vec4("normalized(vec4) including w (current normalized<> over 4 components)", normalized(nraw_off));
    vec3 fix3 = normalized(nraw_off.xyz());
    std::cout << "  Correct 3-direction normalization of xyz only: (" << fix3.x << ", " << fix3.y
              << ", " << fix3.z << ")\n";
    lookat(eye, center, up); // restore

    // ------------------------------------------------------------------
    // Shared triangle for the scale examples:
    //   p0=(0,0,0), p1=(1,1,0), p2=(0,1,1)
    //   e1=(1,1,0), e2=(0,1,1), n0 = normalize(e1 x e2) = (1,-1,1)/sqrt3
    // ------------------------------------------------------------------
    vec3 p0{0, 0, 0}, p1{1, 1, 0}, p2{0, 1, 1};
    vec3 e1 = p1 - p0, e2 = p2 - p0;
    vec3 n0 = normalized(cross(e1, e2));
    std::cout << "\n=== Shared triangle ===\n";
    std::cout << "e1=(" << e1.x << "," << e1.y << "," << e1.z << ") e2=(" << e2.x << "," << e2.y
              << "," << e2.z << ")\n";
    std::cout << "n0 = normalize(e1 x e2) = (" << n0.x << "," << n0.y << "," << n0.z << ")\n";

    auto scale_case = [&](const std::string &title, double sx, double sy, double sz) {
        std::cout << "\n=== " << title << " : S=diag(" << sx << "," << sy << "," << sz << ") ===\n";
        mat<4, 4> S = {{{sx, 0, 0, 0}, {0, sy, 0, 0}, {0, 0, sz, 0}, {0, 0, 0, 1}}};
        std::cout << "det(S) = " << S.det() << "\n";

        // Ground truth: cross product of the SCALED edges (transformed winding geometry).
        vec3 e1s = vec3{sx * e1.x, sy * e1.y, sz * e1.z};
        vec3 e2s = vec3{sx * e2.x, sy * e2.y, sz * e2.z};
        vec3 g = cross(e1s, e2s);
        vec3 ghat = normalized(g);
        std::cout << "scaled edges e1'=(" << e1s.x << "," << e1s.y << "," << e1s.z
                  << ") e2'=(" << e2s.x << "," << e2s.y << "," << e2s.z << ")\n";
        std::cout << "ground-truth cross e1' x e2' = (" << g.x << "," << g.y << "," << g.z
                  << ")  normalized=(" << ghat.x << "," << ghat.y << "," << ghat.z << ")\n";

        // What the project code does: N = S.invert_transpose(); n' = N * n (then normalize later).
        mat<4, 4> N = S.invert_transpose();
        vec4 n_code_raw = N * n4(n0);
        vec4 n_code = normalized(n_code_raw);
        std::cout << "  N = S.invert_transpose() (returned matrix is C/det = (S^{-1})^T):\n" << N;
        print_vec4("code path raw N*n0 (vertex shader, unnormalized, main.cpp:20)", n_code_raw);
        print_vec4("code path normalized (fragment-side result)", n_code);
        vec3 nc3 = n_code.xyz();
        std::cout << "  vs ground-truth scaled-winding normal: dot=" << (nc3 * ghat)
                  << "  angle=" << angle_deg(nc3, ghat) << " deg\n";
        std::cout << "  cross identity check: det(S)*N*n0 direction should equal cross; sign ratio g . nc3 = "
                  << (g * nc3) << "\n";

        // Naive position-style transform of the normal: S * n (wrong for directions).
        vec3 n_naive = normalized(vec3{sx * n0.x, sy * n0.y, sz * n0.z});
        std::cout << "NAIVE S*n normalized = (" << n_naive.x << "," << n_naive.y << "," << n_naive.z
                  << ")  angle vs truth=" << angle_deg(n_naive, ghat) << " deg\n";

        // Lighting consequences with L=(1,1,1)/sqrt3 in the destination space.
        vec3 L = vec3{1, 1, 1} / SQRT3;
        std::cout << "diffuse max(0,n.L), L=(1,1,1)/sqrt3: correct inverse-transpose="
                  << std::max(0.0, nc3 * L) << "  naive S*n=" << std::max(0.0, n_naive * L) << "\n";

        // If the light vector is also pushed through the scaled matrix (the way main.cpp:15
        // reuses ModelView), its direction is anisotropically distorted.
        vec4 lbad = normalized(S * vec4{1, 1, 1, 0.0});
        std::cout << "if light is transformed by S too: l_bad=(" << lbad[0] << "," << lbad[1] << ","
                  << lbad[2] << ") (correct would be (0.577,0.577,0.577))\n";
        std::cout << "  diffuse with correct normal but distorted light = "
                  << std::max(0.0, nc3 * lbad.xyz()) << "\n";

        // Real camera chain + rasterizer cull sign for this triangle.
        mat<4, 4> chain = View * S; // the natural "ModelView = View * Model" integration
        double d_id = screen_abc_det(View, Persp, VP, p0, p1, p2);
        double d_sc = screen_abc_det(chain, Persp, VP, p0, p1, p2);
        std::cout << "screen ABC.det(): identity Model=" << d_id
                  << "  with this scale=" << d_sc
                  << "  -> rasterize() culls when det<1 (our_gl.cpp:32): "
                  << (d_sc < 1 ? "CULLED" : "PASSES") << "\n";
        return N;
    };

    scale_case("Example A", 2.0, 1.0, 1.0);
    scale_case("Example B", 2.0, 3.0, 1.0);
    scale_case("Uniform sanity", 2.0, 2.0, 2.0);

    // ------------------------------------------------------------------
    // 5. Singular matrices.
    // ------------------------------------------------------------------
    std::cout << "\n=== 5. Singular scale S=diag(2,0,1) (zero on y) ===\n";
    mat<4, 4> Ssing = {{{2, 0, 0, 0}, {0, 0, 0, 0}, {0, 0, 1, 0}, {0, 0, 0, 1}}};
    std::cout << "det(S) = " << Ssing.det() << "  (invert_transpose denominator = C[0].rows[0] = det)\n";
    mat<4, 4> Nsing;
    try {
        Nsing = Ssing.invert_transpose();
        std::cout << "S.invert_transpose() returned (no guard):\n" << Nsing;
        vec4 bad = Nsing * n4(n0);
        print_vec4("N*n0", bad);
        vec4 bnorm = normalized(bad);
        print_vec4("normalized(N*n0)", bnorm);
        std::cout << "isnan/isfinite checks: raw x isnan=" << std::isnan(bad[0])
                  << " y isinf=" << std::isinf(bad[1])
                  << " normalized x isnan=" << std::isnan(bnorm[0]) << "\n";
    } catch (...) {
        std::cout << "(exception)\n";
    }
    vec4 zero_n = normalized(vec4{0, 0, 0, 0});
    print_vec4("normalized(zero vector) [norm()=0 -> 0/0]", zero_n);

    std::cout << "\n--- Singular scale variants through the REAL camera/rasterizer chain ---\n";
    mat<4, 4> Ss_y = Ssing; // diag(2,0,1): collapses model y (== camera up in this setup)
    mat<4, 4> Ss_z = {{{2, 0, 0, 0}, {0, 1, 0, 0}, {0, 0, 0, 0}, {0, 0, 0, 1}}}; // diag(2,1,0)
    std::cout << "diag(2,0,1) ABC.det=" << screen_abc_det(View * Ss_y, Persp, VP, p0, p1, p2)
              << " -> " << (screen_abc_det(View * Ss_y, Persp, VP, p0, p1, p2) < 1 ? "culled (degenerate screen area)" : "reaches fragment shader") << "\n";
    std::cout << "diag(2,1,0) ABC.det=" << screen_abc_det(View * Ss_z, Persp, VP, p0, p1, p2)
              << " -> " << (screen_abc_det(View * Ss_z, Persp, VP, p0, p1, p2) < 1 ? "culled" : "PASSES -> NaN normals reach lighting") << "\n";

    // ------------------------------------------------------------------
    // 6. Negative scale (orientation reversal).
    // ------------------------------------------------------------------
    std::cout << "\n=== 6. Negative scale S=diag(-1,1,1) (mirror through yz plane) ===\n";
    mat<4, 4> Sneg = {{{-1, 0, 0, 0}, {0, 1, 0, 0}, {0, 0, 1, 0}, {0, 0, 0, 1}}};
    std::cout << "det(S) = " << Sneg.det() << " (negative -> orientation reversing)\n";
    mat<4, 4> Nneg = Sneg.invert_transpose();
    vec4 nn = normalized(Nneg * n4(n0));
    print_vec4("N*n0 normalized = M^{-T} n0 (covector transform of authored normal)", nn);
    vec3 e1n = vec3{-e1.x, e1.y, e1.z}, e2n = vec3{-e2.x, e2.y, e2.z};
    vec3 gn = normalized(cross(e1n, e2n));
    std::cout << "transformed same-winding edge cross normalized = (" << gn.x << "," << gn.y << ","
              << gn.z << ")\n";
    std::cout << "identity (M e1)x(M e2) = det(M)*M^{-T}(e1 x e2): the two differ by sign(det)=-1\n";
    std::cout << "  dot(Nn, winding-cross) = " << (nn.xyz() * gn) << "  -> antiparallel\n";
    double d0 = screen_abc_det(View, Persp, VP, p0, p1, p2);
    double dn = screen_abc_det(View * Sneg, Persp, VP, p0, p1, p2);
    std::cout << "screen ABC.det identity=" << d0 << " (" << (d0 < 1 ? "culled" : "pass")
              << ")  negative-scale=" << dn << " (" << (dn < 1 ? "CULLED" : "pass") << ")\n";

    // ------------------------------------------------------------------
    // 7. Tangent-space normal-map input under non-uniform scale.
    //    Original orthonormal Darboux frame, axes diagonal to scale axes:
    //      T0 = (1,1,0)/sqrt2, B0 = (0,0,1), N0 = T0 x B0 = (1,-1,0)/sqrt2
    //    Triangle p0=0, p1=T0, p2=B0; uv0=(0,0), uv1=(1,0), uv2=(0,1) => U=I.
    //    Scale S=diag(2,1,1); normal-map texel n_ts = (1,0,1)/sqrt2.
    // ------------------------------------------------------------------
    std::cout << "\n=== 7. Tangent normal-map input under S=diag(2,1,1) ===\n";
    vec3 T0{1 / SQRT2, 1 / SQRT2, 0};
    vec3 B0{0, 0, 1};
    vec3 N0 = cross(T0, B0);
    vec3 q0{0, 0, 0}, q1 = T0, q2 = B0;
    vec2 uv0{0, 0}, uv1{1, 0}, uv2{0, 1};
    vec3 nts = vec3{1, 0, 1} / SQRT2;
    std::cout << "original frame T0=(" << T0.x << "," << T0.y << "," << T0.z
              << ") B0=(" << B0.x << "," << B0.y << "," << B0.z << ") N0=(" << N0.x << "," << N0.y
              << "," << N0.z << ")\n";

    // Faithful replica of the shader state: D's third row is the inverse-transpose
    // transform of the OBJ vertex normal (main.cpp:20 -> normalized at main.cpp:32),
    // while D's first two rows come from the SCALED position edges (main.cpp:27-31).
    mat<4, 4> S7 = {{{2, 0, 0, 0}, {0, 1, 0, 0}, {0, 0, 1, 0}, {0, 0, 0, 1}}};
    vec4 geo_transformed = S7.invert_transpose() * n4(N0);
    vec4 nc_tan = shader_style_tangent_map(n4(q0), n4(vec3{2 * q1.x, q1.y, q1.z}), n4(q2), uv0, uv1,
                                           uv2, geo_transformed, n4(nts));
    print_vec4("code result n = normalize(D^T * n_tan) [main.cpp:35]", nc_tan);

    // Reference: reconstruct the pre-scale perturbed model normal in the ORIGINAL
    // orthonormal frame, then apply the correct normal matrix S^{-T} to the whole
    // decoded direction (the consistent normal-transform boundary).
    vec3 n_model = nts.x * T0 + nts.y * B0 + nts.z * N0;
    vec3 n_correct_raw{0.5 * n_model.x, 1.0 * n_model.y, 1.0 * n_model.z}; // S^{-T}=diag(1/2,1,1)
    vec3 n_correct = normalized(n_correct_raw);
    std::cout << "authored perturbed model normal n_model = (" << n_model.x << "," << n_model.y
              << "," << n_model.z << ")\n";
    print_vec3("correct after S^{-T} and normalize", n_correct);
    std::cout << "angle between code tangent-mapped n and correct normal = "
              << angle_deg(nc_tan.xyz(), n_correct) << " deg, dot=" << (nc_tan.xyz() * n_correct) << "\n";

    // Frame axes exactly as the code builds them after scale.
    vec3 T1 = normalized(vec3{2 * T0.x, T0.y, T0.z});
    vec3 B1 = normalized(vec3{2 * B0.x, B0.y, B0.z});
    vec3 Ng1 = normalized(geo_transformed.xyz());
    print_vec3("code frame T1 (normalized scaled edge)", T1);
    print_vec3("code frame B1 (normalized scaled edge)", B1);
    print_vec3("code frame Ng1 (inverse-transpose vertex normal)", Ng1);
    std::cout << "T1.B1=" << (T1 * B1)
              << " (unscaled T0.B0=0; anisotropic position-style scaling skews the edge frame)\n";
    std::cout << "handedness: dot(T1 x B1, Ng1) = " << (cross(T1, B1) * Ng1) << " (>0 right-handed here)\n";

    // Negative-scale variant of the same tangent frame (Sneg = diag(-1,1,1), section 6).
    vec3 T1n = normalized(vec3{-T0.x, T0.y, T0.z});
    vec3 B1n = B0;
    vec3 Ng1n = normalized((Sneg.invert_transpose() * n4(N0)).xyz());
    print_vec3("negative-scale T1n", T1n);
    print_vec3("negative-scale Ng1n", Ng1n);
    std::cout << "negative-scale handedness dot(T1n x B1n, Ng1n) = " << (cross(T1n, B1n) * Ng1n)
              << "  (<0 => the code's Darboux frame becomes left-handed under det(M)<0)\n";

    // ------------------------------------------------------------------
    // 8. Translation + non-uniform scale inside the SAME 4x4 matrix fed to
    //    invert_transpose(): demonstrates the w-contamination of vec4 normals.
    //    M = T(10,20,30) * S_A.
    // ------------------------------------------------------------------
    std::cout << "\n=== 8. M = Translation(10,20,30) * diag(2,1,1), full 4x4 inverse-transpose on n(w=0) ===\n";
    mat<4, 4> Tt = {{{1, 0, 0, 10}, {0, 1, 0, 20}, {0, 0, 1, 30}, {0, 0, 0, 1}}};
    mat<4, 4> SA = {{{2, 0, 0, 0}, {0, 1, 0, 0}, {0, 0, 1, 0}, {0, 0, 0, 1}}}; // Example A scale
    mat<4, 4> Mt = Tt * SA;
    std::cout << "M = T(10,20,30) * diag(2,1,1):\n" << Mt;
    vec4 nraw_t = Mt.invert_transpose() * n4(n0);
    print_vec4("M.invert_transpose()*n (a direction has input w=0, but the 4x4 normal matrix yields nonzero w)",
               nraw_t);
    print_vec4("current normalized(vec4) including the bogus w component", normalized(nraw_t));
    print_vec3("fixed boundary: normalize only the xyz direction", normalized(nraw_t.xyz()));
    vec3 expA = normalized((SA.invert_transpose() * n4(n0)).xyz());
    print_vec3("expected correct 3D normal = normalize(S_A^{-T} n0)", expA);

    // ------------------------------------------------------------------
    // 9. Downstream lighting arithmetic with the singular-case NaN normal,
    //    replicating main.cpp:36-42 exactly (to state the observed failure mode).
    // ------------------------------------------------------------------
    std::cout << "\n=== 9. Fragment lighting simulation with NaN normal (main.cpp:36-42 arithmetic) ===\n";
    {
        vec4 nNaN = normalized(Nsing * n4(n0)); // same value as section 5
        vec4 lFin = normalized(vec4{0.816497, 0.408248, 0.408248, 0.0});
        vec4 rNaN = normalized(nNaN * (nNaN * lFin) * 2.0 - lFin);
        double ndotl = nNaN * lFin;
        double diffuse = 1.0 * std::max(0.0, ndotl);
        double rz = rNaN[2];
        double specular = (0.5 + 2.0 * 1.0 / 255.0) * std::pow(std::max(rz, 0.0), 35);
        double factor = 0.4 + diffuse + specular;
        std::cout << "n.l=" << ndotl << "  r.z=" << rz << "\n";
        std::cout << "diffuse=max(0,n.l)=" << diffuse << "  specular=" << specular
                  << "  total light factor=" << factor << "\n";
        double texel = 200.0;
        int stored = std::min<int>(255, texel * factor); // same conversion as main.cpp:41-42
        std::cout << "framebuffer channel for texel=200: std::min<int>(255, 200*factor)=" << stored
                  << "  (NaN->int conversion; on x86-64/g++ this is INT_MIN, truncated to uint8_t 0 => black)\n";
        std::cout << "argument-order detail: diffuse uses std::max(0., n.l) -> "
                  << std::max(0.0, ndotl) << " (NaN is 2nd arg, comparison false -> picks 0);\n";
        std::cout << "  specular uses std::max(r.z, 0.) with r.z=NaN FIRST -> "
                  << std::max(rNaN[2], 0.0) << " (NaN propagates into pow and the color factor)\n";
        std::cout << "std::max(0.0, NaN)=" << std::max(0.0, std::numeric_limits<double>::quiet_NaN())
                  << " vs std::max(NaN,0.0)=" << std::max(std::numeric_limits<double>::quiet_NaN(), 0.0)
                  << "\n";
    }

    std::cout << "\nDone.\n";
    return 0;
}