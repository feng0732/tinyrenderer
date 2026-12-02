#include <algorithm>
#include <utility>
#include "our_gl.h"

mat<4,4> ModelView, Viewport, Perspective; // "OpenGL" state matrices
std::vector<double> zbuffer;               // depth buffer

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
    zbuffer = std::vector(width*height, -1000.);
}

namespace {

// Signed edge function W(a,b,p) = cross(b-a, p-a).
// It is affine in p, vanishes exactly on the line through a and b and its
// sign tells which side of the directed edge a->b the point p lies on.
// The screen coordinate convention of this renderer is x to the right and
// y upwards (the Viewport maps NDC y with a positive scale and TGA rows are
// stored bottom-up), so positive W is the left side of a directed edge.
inline double edge_function(const vec2 &a, const vec2 &b, const vec2 &p) {
    return (b.x-a.x)*(p.y-a.y) - (b.y-a.y)*(p.x-a.x);
}

// Top-left fill convention for a single edge of a triangle.
//
// A sample center sitting exactly on an edge is owned by the triangle only
// when that edge is a "top" edge (horizontal, with the rest of the triangle
// on its lower side, i.e. the uppermost horizontal edge) or a "left" edge
// (a non-horizontal left silhouette edge). The classification only depends on
// the geometry of the edge and of the opposite vertex, never on the order in
// which the three vertices were supplied. Therefore two neighbouring
// triangles that share an edge put their opposite vertices on opposite sides
// of it and classify the shared edge on opposite sides as well: the boundary
// samples are accepted by exactly one of the two triangles, which removes
// both double fills and cracks along common edges for either winding.
inline bool is_top_left_edge(const vec2 &a, const vec2 &b, const vec2 &opposite) {
    if (a.y == b.y) {
        // Horizontal edge: it is the top edge exactly when the triangle lies
        // below it (opposite vertex has the smaller screen y).
        return opposite.y < a.y;
    }
    // Non-horizontal edge: traverse it from its lower endpoint to its upper
    // endpoint. It is a left edge exactly when the triangle (the opposite
    // vertex) lies to the right of that upward direction.
    vec2 lo = a, hi = b;
    if (lo.y > hi.y) std::swap(lo, hi);
    return edge_function(lo, hi, opposite) < 0.0;
}

// Membership test for one barycentric coordinate. `bc` is the barycentric
// weight of the vertex opposite the edge (a,b); it is positive on the
// interior side, zero on the edge and negative outside. Interior samples are
// accepted, boundary samples follow the top-left rule and exterior ones are
// rejected.
inline bool edge_sample_accepted(const double bc, const vec2 &a, const vec2 &b, const vec2 &opposite) {
    if (bc < 0.0) return false;
    if (bc > 0.0) return true;
    return is_top_left_edge(a, b, opposite);
}

} // namespace

void rasterize(const Triangle &clip, const IShader &shader, TGAImage &framebuffer) {
    vec4 ndc[3]    = { clip[0]/clip[0].w, clip[1]/clip[1].w, clip[2]/clip[2].w };                // normalized device coordinates
    vec2 screen[3] = { (Viewport*ndc[0]).xy(), (Viewport*ndc[1]).xy(), (Viewport*ndc[2]).xy() }; // screen coordinates

    // Twice the signed area of the screen-space triangle; identical to the
    // determinant of the homogeneous vertex matrix used previously. It is
    // also the common denominator of the barycentric coordinates below.
    const double area2 = edge_function(screen[0], screen[1], screen[2]);
    if (area2 == 0.0) return; // degenerate (collinear/repeated) triangle: no interior to rasterize

    auto [bbminx,bbmaxx] = std::minmax({screen[0].x, screen[1].x, screen[2].x}); // bounding box for the triangle
    auto [bbminy,bbmaxy] = std::minmax({screen[0].y, screen[1].y, screen[2].y}); // defined by its top left and bottom right corners
#pragma omp parallel for
    for (int x=std::max<int>(bbminx, 0); x<=std::min<int>(bbmaxx, framebuffer.width()-1); x++) {         // clip the bounding box by the screen
        for (int y=std::max<int>(bbminy, 0); y<=std::min<int>(bbmaxy, framebuffer.height()-1); y++) {
            const vec2 p{static_cast<double>(x), static_cast<double>(y)}; // integer pixel center

            // Edge functions of the three cyclic edges. With integer pixel
            // centers and integer screen vertices these are exact integers,
            // so an edge hit is detected without floating-point ambiguity.
            const double w01 = edge_function(screen[0], screen[1], p); // edge opposite vertex 2
            const double w12 = edge_function(screen[1], screen[2], p); // edge opposite vertex 0
            const double w20 = edge_function(screen[2], screen[0], p); // edge opposite vertex 1

            // Barycentric coordinates of {x,y} w.r.t. the triangle, expressed
            // through the same edge functions (the affine weights sum to 1
            // and are independent of the vertex winding).
            const vec3 bc_screen{ w12/area2, w20/area2, w01/area2 };
            vec3 bc_clip   = { bc_screen.x/clip[0].w, bc_screen.y/clip[1].w, bc_screen.z/clip[2].w };     // check https://github.com/ssloy/tinyrenderer/wiki/Technical-difficulties-linear-interpolation-with-perspective-deformations
            bc_clip = bc_clip / (bc_clip.x + bc_clip.y + bc_clip.z);

            // Top-left aware inside test: negative barycentric coordinate =>
            // the pixel is outside; a zero coordinate is a shared boundary
            // and is owned according to the top-left convention above.
            if (!edge_sample_accepted(bc_screen.x, screen[1], screen[2], screen[0])) continue;
            if (!edge_sample_accepted(bc_screen.y, screen[2], screen[0], screen[1])) continue;
            if (!edge_sample_accepted(bc_screen.z, screen[0], screen[1], screen[2])) continue;

            double z = bc_screen * vec3{ ndc[0].z, ndc[1].z, ndc[2].z };   // linear interpolation of the depth
            if (z <= zbuffer[x+y*framebuffer.width()]) continue;   // discard fragments that are too deep w.r.t. the z-buffer
            auto [discard, color] = shader.fragment(bc_clip);
            if (discard) continue;                                 // fragment shader can discard current fragment
            zbuffer[x+y*framebuffer.width()] = z;                  // update the z-buffer
            framebuffer.set(x, y, color);                          // update the framebuffer
        }
    }
}
