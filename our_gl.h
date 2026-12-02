#include "tgaimage.h"
#include "geometry.h"

void lookat(const vec3 eye, const vec3 center, const vec3 up);
void init_perspective(const double f);
void init_viewport(const int x, const int y, const int w, const int h);
void init_zbuffer(const int width, const int height);

struct IShader {
    static TGAColor sample2D(const TGAImage &img, const vec2 &uvf) {
        return img.get(uvf[0] * img.width(), uvf[1] * img.height());
    }
    virtual std::pair<bool,TGAColor> fragment(const vec3 bar) const = 0;
};

typedef vec4 Triangle[3]; // a triangle primitive is made of three ordered points
void rasterize(const Triangle &clip, const IShader &shader, TGAImage &framebuffer);

// Line segment rasterization.
//
// The endpoints are expressed in framebuffer pixel units, using the same
// integer-lattice pixel-center convention as rasterize() (pixel (x,y) is the
// lattice point (x,y)). Fractional coordinates are therefore supported and
// behave as sub-pixel endpoints. `thickness` is the nominal stroke width in
// pixels (1.0 selects the one-pixel core chain).
//
// The result is a pure function of the segment geometry, so drawing p0->p1
// and p1->p0 paints the identical set of pixels. The coverage is a continuous
// 8-connected chain that includes both endpoints (or their nearest in-frame
// pixels when an endpoint lies outside the framebuffer), and the thick stroke
// keeps a direction-independent width. All enumeration and writes are clipped
// to the framebuffer rectangle: out-of-range endpoints never cause an
// out-of-bounds access and only visible pixels are touched.
void line(const vec2 &p0, const vec2 &p1, TGAImage &framebuffer,
          const TGAColor &color, double thickness = 1.0);

// Scalar convenience form: fractional endpoint coordinates and thickness.
inline void line(double x0, double y0, double x1, double y1,
                 TGAImage &framebuffer, const TGAColor &color,
                 double thickness = 1.0) {
    line(vec2{x0, y0}, vec2{x1, y1}, framebuffer, color, thickness);
}

// Historical integer call shape (the classic tinyrenderer line() signature):
// integer arguments convert exactly to the sub-pixel implementation, keeping
// existing call sites and their inclusive endpoint / axis-aligned results.
// The thickness stays a double so mixed integer/floating call arguments never
// make overload resolution ambiguous.
inline void line(int x0, int y0, int x1, int y1,
                 TGAImage &framebuffer, const TGAColor &color,
                 double thickness = 1.0) {
    line(static_cast<double>(x0), static_cast<double>(y0),
         static_cast<double>(x1), static_cast<double>(y1),
         framebuffer, color, thickness);
}

