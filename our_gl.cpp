#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>
#include "our_gl.h"

mat<4,4> ModelView, Viewport, Perspective; // "OpenGL" state matrices
std::vector<double> zbuffer;               // depth buffer

namespace {
constexpr double kNearW      = 1e-6;   // homogeneous w of the near clipping plane (eye w == 0 is singular)
constexpr double kDepthClear = -1000.; // depth value stored for untouched pixels

bool is_finite(const vec2 &v) {
    return std::isfinite(v.x) && std::isfinite(v.y);
}

bool is_finite(const vec3 &v) {
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

bool is_finite(const vec4 &v) {
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z) && std::isfinite(v.w);
}

// A vertex of the (possibly near-plane clipped) primitive. `bar` is the barycentric
// weight of this vertex with respect to the ORIGINAL triangle: the basis vectors for
// untouched vertices, interpolated weights for vertices created by clipping. Keeping
// it lets the fragment shader receive weights of the original triangle even when the
// primitive has been trimmed, exactly like the unclipped call chain.
struct ClipVertex {
    vec4 clip; // homogeneous clip-space position
    vec3 bar;  // barycentric weights w.r.t the original triangle
};

ClipVertex lerp(const ClipVertex &a, const ClipVertex &b, const double t) {
    return { a.clip + (b.clip - a.clip)*t, a.bar + (b.bar - a.bar)*t };
}

// Sutherland-Hodgman clipping of the triangle against the near plane w >= kNearW.
// Returns the vertices of the surviving polygon in order. The original triangle is
// returned verbatim on the fast path so that its arithmetic stays bit-identical.
std::vector<ClipVertex> clip_near_plane(const Triangle &tri) {
    const ClipVertex in[3] = { {tri[0], {1,0,0}}, {tri[1], {0,1,0}}, {tri[2], {0,0,1}} };
    if (in[0].clip.w>=kNearW && in[1].clip.w>=kNearW && in[2].clip.w>=kNearW)
        return { in[0], in[1], in[2] };

    std::vector<ClipVertex> out;
    out.reserve(4);
    for (int i=0; i<3; i++) {
        const ClipVertex &a = in[i];
        const ClipVertex &b = in[(i+1)%3];
        const bool a_in = a.clip.w>=kNearW;
        const bool b_in = b.clip.w>=kNearW;
        if (a_in) out.push_back(a);
        if (a_in != b_in) {                       // the edge crosses the plane
            const double t = (kNearW - a.clip.w) / (b.clip.w - a.clip.w);
            ClipVertex p = lerp(a, b, t);
            p.clip.w = kNearW;                    // snap to the plane, avoid a 0/0 on projection
            if (is_finite(p.clip)) out.push_back(p);
        }
    }
    return out;
}

void rasterize_triangle(const ClipVertex &A, const ClipVertex &B, const ClipVertex &C,
                        const IShader &shader, TGAImage &framebuffer) {
    const int width  = framebuffer.width();
    const int height = framebuffer.height();
    if (width<=0 || height<=0) return;

    vec4 ndc[3]    = { A.clip/A.clip.w, B.clip/B.clip.w, C.clip/C.clip.w };           // normalized device coordinates
    vec2 screen[3] = { (Viewport*ndc[0]).xy(),
                       (Viewport*ndc[1]).xy(),
                       (Viewport*ndc[2]).xy() };                                     // screen coordinates
    if (!is_finite(ndc[0].xyz()) || !is_finite(ndc[1].xyz()) || !is_finite(ndc[2].xyz()) ||
        !is_finite(screen[0])   || !is_finite(screen[1])   || !is_finite(screen[2]))
        return;                                                                       // non-representable projection

    mat<3,3> ABC = {{ {screen[0].x, screen[0].y, 1.}, {screen[1].x, screen[1].y, 1.}, {screen[2].x, screen[2].y, 1.} }};
    const double det = ABC.det();
    if (!std::isfinite(det) || det<1) return; // backface culling + discarding triangles that cover less than a pixel

    const mat<3,3> inverse = ABC.invert_transpose();                                  // same for every fragment of this triangle
    const vec3 ndcz{ ndc[0].z, ndc[1].z, ndc[2].z };
    const double w[3] = { A.clip.w, B.clip.w, C.clip.w };

    auto [bbminx,bbmaxx] = std::minmax({screen[0].x, screen[1].x, screen[2].x});       // bounding box for the triangle
    auto [bbminy,bbmaxy] = std::minmax({screen[0].y, screen[1].y, screen[2].y});       // defined by its top left and bottom right corners

    // Clip the bounding box by the screen. The double->int conversion happens only after
    // clamping: converting an out-of-range floating point value is undefined behaviour.
    const double xlo = std::max(bbminx, 0.), xhi = std::min(bbmaxx, double(width -1));
    const double ylo = std::max(bbminy, 0.), yhi = std::min(bbmaxy, double(height-1));
    if (xlo>xhi || ylo>yhi) return;
    const int x0 = static_cast<int>(xlo), x1 = static_cast<int>(xhi);
    const int y0 = static_cast<int>(ylo), y1 = static_cast<int>(yhi);

#pragma omp parallel for
    for (int x=x0; x<=x1; x++) {
        for (int y=y0; y<=y1; y++) {
            vec3 bc_screen = inverse * vec3{static_cast<double>(x), static_cast<double>(y), 1.}; // barycentric coordinates of {x,y} w.r.t the triangle
            if (!is_finite(bc_screen)) continue;                  // numerical garbage
            if (bc_screen.x<0 || bc_screen.y<0 || bc_screen.z<0) continue; // negative barycentric coordinate => the pixel is outside the triangle
            const double z = bc_screen * ndcz;                    // perspective-correct depth: ndc z is affine in screen space
            if (!std::isfinite(z)) continue;                      // refuse non-finite depths
            const std::size_t idx = std::size_t(x) + std::size_t(y)*std::size_t(width);
            if (idx >= zbuffer.size()) continue;                  // never write outside the depth buffer
            if (z <= zbuffer[idx]) continue;                      // discard fragments that are too deep w.r.t the z-buffer
            vec3 bc_clip   = { bc_screen.x/w[0], bc_screen.y/w[1], bc_screen.z/w[2] }; // check https://github.com/ssloy/tinyrenderer/wiki/Technical-difficulties-linear-interpolation-with-perspective-deformations
            const double inv_w_sum = bc_clip.x + bc_clip.y + bc_clip.z;
            if (!std::isfinite(inv_w_sum) || inv_w_sum==0.) continue; // protect the normalization and the division below
            bc_clip = bc_clip / inv_w_sum;
            if (!is_finite(bc_clip)) continue;
            // Map the (perspective-correct) weights of the (possibly clipped) primitive
            // back to the barycentric weights of the original triangle. For the fast
            // path this is the identity and reproduces the historical behaviour.
            const vec3 bar = A.bar*bc_clip.x + B.bar*bc_clip.y + C.bar*bc_clip.z;
            auto [discard, color] = shader.fragment(bar);
            if (discard) continue;                                // fragment shader can discard current fragment
            zbuffer[idx] = z;                                     // update the z-buffer
            framebuffer.set(x, y, color);                         // update the framebuffer
        }
    }
}
} // namespace

void lookat(const vec3 eye, const vec3 center, const vec3 up) {
    vec3 n = normalized(eye-center);
    vec3 l = normalized(cross(up,n));
    vec3 m = normalized(cross(n, l));
    ModelView = mat<4,4>{{{l.x,l.y,l.z,0}, {m.x,m.y,m.z,0}, {n.x,n.y,n.z,0}, {0,0,0,1}}} *
                mat<4,4>{{{1,0,0,-center.x}, {0,1,0,-center.y}, {0,0,1,-center.z}, {0,0,0,1}}};
}

void init_perspective(const double f) {
    Perspective = {{{1,0,0,0}, {0,1,0,0}, {0,0,1,0}, {0,0, -1/f,1}}};
}

void init_viewport(const int x, const int y, const int w, const int h) {
    Viewport = {{{w/2., 0, 0, x+w/2.}, {0, h/2., 0, y+h/2.}, {0,0,1,0}, {0,0,0,1}}};
}

void init_zbuffer(const int width, const int height) {
    zbuffer = std::vector(width*height, kDepthClear);
}

void rasterize(const Triangle &clip, const IShader &shader, TGAImage &framebuffer) {
    const int width  = framebuffer.width();
    const int height = framebuffer.height();
    if (width<=0 || height<=0) return;

    for (int i=0; i<3; i++)
        if (!is_finite(clip[i])) return;          // refuse triangles with NaN/inf vertices

    const std::size_t npixels = std::size_t(width)*std::size_t(height);
    if (zbuffer.size() < npixels) zbuffer.resize(npixels, kDepthClear); // clamp depth writes to the buffer

    const std::vector<ClipVertex> poly = clip_near_plane(clip);
    for (std::size_t i=1; i+1<poly.size(); i++)
        rasterize_triangle(poly[0], poly[i], poly[i+1], shader, framebuffer);
}
