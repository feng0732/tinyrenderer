#include <algorithm>
#include <cmath>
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

void rasterize(const Triangle &clip, const IShader &shader, TGAImage &framebuffer) {
    vec4 ndc[3]    = { clip[0]/clip[0].w, clip[1]/clip[1].w, clip[2]/clip[2].w };                // normalized device coordinates
    vec2 screen[3] = { (Viewport*ndc[0]).xy(), (Viewport*ndc[1]).xy(), (Viewport*ndc[2]).xy() }; // screen coordinates

    mat<3,3> ABC = {{ {screen[0].x, screen[0].y, 1.}, {screen[1].x, screen[1].y, 1.}, {screen[2].x, screen[2].y, 1.} }};
    if (ABC.det()<1) return; // backface culling + discarding triangles that cover less than a pixel

    auto [bbminx,bbmaxx] = std::minmax({screen[0].x, screen[1].x, screen[2].x}); // bounding box for the triangle
    auto [bbminy,bbmaxy] = std::minmax({screen[0].y, screen[1].y, screen[2].y}); // defined by its top left and bottom right corners
#pragma omp parallel for
    for (int x=std::max<int>(bbminx, 0); x<=std::min<int>(bbmaxx, framebuffer.width()-1); x++) {         // clip the bounding box by the screen
        for (int y=std::max<int>(bbminy, 0); y<=std::min<int>(bbmaxy, framebuffer.height()-1); y++) {
            vec3 bc_screen = ABC.invert_transpose() * vec3{static_cast<double>(x), static_cast<double>(y), 1.}; // barycentric coordinates of {x,y} w.r.t the triangle
            vec3 bc_clip   = { bc_screen.x/clip[0].w, bc_screen.y/clip[1].w, bc_screen.z/clip[2].w };     // check https://github.com/ssloy/tinyrenderer/wiki/Technical-difficulties-linear-interpolation-with-perspective-deformations
            bc_clip = bc_clip / (bc_clip.x + bc_clip.y + bc_clip.z);
            if (bc_screen.x<0 || bc_screen.y<0 || bc_screen.z<0) continue; // negative barycentric coordinate => the pixel is outside the triangle
            double z = bc_screen * vec3{ ndc[0].z, ndc[1].z, ndc[2].z };   // linear interpolation of the depth
            if (z <= zbuffer[x+y*framebuffer.width()]) continue;   // discard fragments that are too deep w.r.t the z-buffer
            auto [discard, color] = shader.fragment(bc_clip);
            if (discard) continue;                                 // fragment shader can discard current fragment
            zbuffer[x+y*framebuffer.width()] = z;                  // update the z-buffer
            framebuffer.set(x, y, color);                          // update the framebuffer
        }
    }
}

namespace {

// Squared distance from point P=(px,py) to the closed segment [A,B].
// The projection parameter is clamped to [0,1], so endpoints act as caps and
// the result is invariant under swapping A and B.
double dist_sq_to_segment(const double px, const double py,
                          const double ax, const double ay,
                          const double bx, const double by) {
    const double vx = bx - ax, vy = by - ay;
    const double wx = px - ax, wy = py - ay;
    const double len2 = vx*vx + vy*vy;
    double t = (len2 > 0.0) ? (wx*vx + wy*vy) / len2 : 0.0;
    t = std::max(0.0, std::min(1.0, t));
    const double cx = ax + vx*t, cy = ay + vy*t;
    const double dx = px - cx, dy = py - cy;
    return dx*dx + dy*dy;
}

// Classic integer Bresenham core, matching the historical tinyrenderer
// line() result.  Transposition plus left-to-right canonicalization makes the
// pixel set independent of endpoint order; the inclusive loop covers both
// endpoints; the per-pixel bounds test keeps out-of-frame coordinates safe.
void rasterize_bresenham_core(int ax, int ay, int bx, int by,
                              TGAImage &framebuffer, const TGAColor &color) {
    const int W = framebuffer.width();
    const int H = framebuffer.height();
    const bool steep = std::abs(ax - bx) < std::abs(ay - by);
    if (steep) { std::swap(ax, ay); std::swap(bx, by); }
    if (ax > bx) { std::swap(ax, bx); std::swap(ay, by); }
    const int dx  = bx - ax;   // >= 0 after canonicalization
    const int dy  = by - ay;
    const int ady = std::abs(dy);
    int y = ay;
    int ierror = 0;
    for (int x = ax; x <= bx; ++x) {
        const int px = steep ? y : x; // de-transpose
        const int py = steep ? x : y;
        if (px >= 0 && px < W && py >= 0 && py < H)
            framebuffer.set(px, py, color);
        ierror += 2 * ady;
        if (ierror > dx) {
            y += (dy > 0 ? 1 : -1);
            ierror -= 2 * dx;
        }
    }
}

} // namespace

void line(const vec2 &p0, const vec2 &p1, TGAImage &framebuffer,
          const TGAColor &color, const double thickness) {
    const int W = framebuffer.width();
    const int H = framebuffer.height();
    if (W <= 0 || H <= 0) return;

    // A non-positive / non-finite thickness falls back to the one-pixel core.
    const double width = (std::isfinite(thickness) && thickness > 1.0) ? thickness : 1.0;

    // ------------------------------------------------------------------
    // Pass 1: the continuous core chain.
    //
    // Integer-valued endpoints of moderate size use the exact canonical
    // Bresenham walk (preserving the classic compatibility result).  Genuinely
    // fractional (sub-pixel) endpoints -- or spans too large to walk column by
    // column -- use a direction-canonicalized major-axis scan with rounded
    // interpolation.  In both cases the canonical orientation depends only on
    // the unordered endpoint pair, so reversing the arguments paints the same
    // pixels; the chain is 8-connected with no holes.
    // ------------------------------------------------------------------
    constexpr double kIntCoordLimit = 1.0e8;
    constexpr double kIntSpanLimit  = 2.0e6;
    const bool integer_core =
        std::isfinite(p0.x) && std::isfinite(p0.y) &&
        std::isfinite(p1.x) && std::isfinite(p1.y) &&
        p0.x == std::floor(p0.x) && p0.y == std::floor(p0.y) &&
        p1.x == std::floor(p1.x) && p1.y == std::floor(p1.y) &&
        std::abs(p0.x) <= kIntCoordLimit && std::abs(p0.y) <= kIntCoordLimit &&
        std::abs(p1.x) <= kIntCoordLimit && std::abs(p1.y) <= kIntCoordLimit &&
        std::max(std::abs(p0.x - p1.x), std::abs(p0.y - p1.y)) <= kIntSpanLimit;

    if (integer_core) {
        rasterize_bresenham_core(static_cast<int>(p0.x), static_cast<int>(p0.y),
                                 static_cast<int>(p1.x), static_cast<int>(p1.y),
                                 framebuffer, color);
    } else {
        const bool steep = std::abs(p0.x - p1.x) < std::abs(p0.y - p1.y);
        double u0 = steep ? p0.y : p0.x;
        double v0 = steep ? p0.x : p0.y;
        double u1 = steep ? p1.y : p1.x;
        double v1 = steep ? p1.x : p1.y;
        if (u0 > u1) { // canonical left-to-right orientation (direction independent)
            std::swap(u0, u1);
            std::swap(v0, v1);
        }

        const int major_limit = steep ? H - 1 : W - 1;
        const double k_lo = std::max(std::floor(u0), 0.0);
        const double k_hi = std::min(std::ceil(u1), static_cast<double>(major_limit));
        if (k_lo <= k_hi) {
            const double du = u1 - u0;
            const double dv = v1 - v0;
            const int k_start = static_cast<int>(k_lo); // k_lo,k_hi in [0,major_limit]
            const int k_end   = static_cast<int>(k_hi);
            for (int k = k_start; k <= k_end; ++k) {
                const double v = (du != 0.0) ? v0 + dv * (static_cast<double>(k) - u0) / du : v0;
                const double vr = std::round(v);
                const int minor_limit = steep ? W - 1 : H - 1; // v maps to x (steep) or y
                if (std::isfinite(vr) && vr >= 0.0 && vr <= static_cast<double>(minor_limit)) {
                    const int vi = static_cast<int>(vr);
                    const int x = steep ? vi : k;   // de-transpose
                    const int y = steep ? k  : vi;
                    framebuffer.set(x, y, color);
                }
            }
        }
    }

    // Explicit endpoint coverage: the nearest lattice pixel to each (possibly
    // fractional) endpoint is always written.  The rounded coordinates are a
    // pure function of the endpoint values, so this stays direction-neutral.
    for (const vec2 *ep : {&p0, &p1}) {
        const double rx = std::round(ep->x);
        const double ry = std::round(ep->y);
        if (std::isfinite(rx) && std::isfinite(ry) &&
            rx >= 0.0 && rx <= static_cast<double>(W - 1) &&
            ry >= 0.0 && ry <= static_cast<double>(H - 1)) {
            framebuffer.set(static_cast<int>(rx), static_cast<int>(ry), color);
        }
    }

    // ------------------------------------------------------------------
    // Pass 2: the thickness band.
    //
    // Every pixel whose center lies within width/2 of the closed segment is
    // painted.  This is the Minkowski capsule of the segment, so the stroke
    // width is uniform along the line and identical under reversal and under
    // transposition (horizontal vs vertical).  The enumerated rectangle is
    // the segment bounding box inflated by the radius and then intersected
    // with the framebuffer; all loop indices are therefore in range and
    // TGAImage::set's own guard is only a second line of defense.
    // ------------------------------------------------------------------
    if (width > 1.0) {
        const double radius = width * 0.5;
        const double minx = std::min(p0.x, p1.x), maxx = std::max(p0.x, p1.x);
        const double miny = std::min(p0.y, p1.y), maxy = std::max(p0.y, p1.y);

        const double bx_lo = std::max(0.0, minx - radius);
        const double bx_hi = std::min(static_cast<double>(W - 1), maxx + radius);
        const double by_lo = std::max(0.0, miny - radius);
        const double by_hi = std::min(static_cast<double>(H - 1), maxy + radius);

        if (bx_lo <= bx_hi && by_lo <= by_hi) {
            const int x_start = static_cast<int>(std::ceil(bx_lo));
            const int x_end   = static_cast<int>(std::floor(bx_hi));
            const int y_start = static_cast<int>(std::ceil(by_lo));
            const int y_end   = static_cast<int>(std::floor(by_hi));
            const double r2 = radius * radius + 1e-12;
            for (int x = x_start; x <= x_end; ++x) {
                for (int y = y_start; y <= y_end; ++y) {
                    if (dist_sq_to_segment(static_cast<double>(x), static_cast<double>(y),
                                           p0.x, p0.y, p1.x, p1.y) <= r2) {
                        framebuffer.set(x, y, color);
                    }
                }
            }
        }
    }
}

