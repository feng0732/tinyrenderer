#include "tgaimage.h"
#include "geometry.h"
#include "texture.h"

void lookat(const vec3 eye, const vec3 center, const vec3 up);
void init_perspective(const double f);
void init_viewport(const int x, const int y, const int w, const int h);
void init_zbuffer(const int width, const int height);

// Perspective-correct barycentric weights.
//
// `bc_screen` are the ordinary (screen-space, affine) barycentric coordinates
// of the fragment w.r.t. the three screen-space triangle vertices, and
// `clip_w[i]` is the clip-space w of vertex i (clip[i].w).  Screen-space
// barycentrics are affine in the fragment position; to interpolate vertex
// attributes correctly under perspective each weight must be divided by the
// corresponding clip w and the result renormalized:
//
//     b_i = (lambda_i / w_i) / sum_j(lambda_j / w_j)
//
// Attributes (UVs, normals, ...) are then interpolated as A = sum_i b_i A_i.
// This is the projective-correct interpolation used by the rasterizer; the
// formula is exact for arbitrary (non-linear across vertices) w values and
// matches a hand-written reference calculation.
inline vec3 perspective_correct_barycentric(const vec3 &bc_screen, const vec3 &clip_w) {
    vec3 bc = { bc_screen[0] / clip_w[0],
                bc_screen[1] / clip_w[1],
                bc_screen[2] / clip_w[2] };
    return bc / (bc[0] + bc[1] + bc[2]);
}

// Perspective-correct interpolation of a per-vertex 2D attribute (texture UVs).
// The input UVs are the raw vertex coordinates (they may be negative or lie
// outside [0,1]); wrap handling happens later, inside the sampler, so that
// interpolation order never creates seams or cross-triangle jumps.
inline vec2 perspective_interpolate_uv(const vec2 uv[3], const vec3 &bar) {
    return uv[0] * bar[0] + uv[1] * bar[1] + uv[2] * bar[2];
}

struct IShader {
    // Existing sampling entry point used by the shading chain.  It keeps the
    // historical signature and the in-range nearest-neighbour mapping, but
    // resolves out-of-range / negative / exact-boundary UVs with the
    // Repeat wrap convention instead of returning an out-of-range (black)
    // TGAImage::get result.  The low-level TGAImage::get contract is unchanged
    // and remains available as the compatibility path.
    static TGAColor sample2D(const TGAImage &img, const vec2 &uvf) {
        return sample_texture(img, uvf[0], uvf[1], WrapMode::Repeat);
    }
    virtual std::pair<bool,TGAColor> fragment(const vec3 bar) const = 0;
};

typedef vec4 Triangle[3]; // a triangle primitive is made of three ordered points
void rasterize(const Triangle &clip, const IShader &shader, TGAImage &framebuffer);

