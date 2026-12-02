// Diagnostic harness for backface-culling / screen-Y-flip sign chain.
// Uses the repository's OWN matrices and predicate (our_gl.cpp / geometry.h),
// plus the real rasterize() for an end-to-end asymmetric-viewport check.
//
// Build (from repo root):
//   g++ -std=c++20 -O2 -Wall -I. diag/diag_report.cpp our_gl.cpp model.cpp tgaimage.cpp -o diag/diag_report
// Run (from repo root):
//   ./diag/diag_report
#include "our_gl.h"
#include "model.h"
#include <iomanip>
#include <iostream>
#include <utility>

extern mat<4, 4> ModelView, Viewport, Perspective; // defined in our_gl.cpp
extern std::vector<double> zbuffer;                // defined in our_gl.cpp

static void print_vec4(const char* name, const vec4& v) {
    std::cout << "    " << name << " = (" << std::fixed << std::setprecision(4)
              << v.x << ", " << v.y << ", " << v.z << ", w=" << v.w << ")\n";
}

// Exact copy of our_gl.cpp:28-32 transform + cull predicate, parameterized by
// the global Viewport that was just installed.
static double screen_det(const Triangle& clip, vec2 screen[3], vec4 ndc[3]) {
    for (int i = 0; i < 3; ++i)
        ndc[i] = clip[i] / clip[i].w;
    for (int i = 0; i < 3; ++i)
        screen[i] = (Viewport * ndc[i]).xy();
    mat<3, 3> ABC = {{ {screen[0].x, screen[0].y, 1.},
                       {screen[1].x, screen[1].y, 1.},
                       {screen[2].x, screen[2].y, 1.} }};
    return ABC.det();
}

static const char* decision(double det) {
    return det < 1.0 ? "CULLED by `ABC.det()<1` (our_gl.cpp:32)"
                     : "KEPT   (det >= 1)";
}

struct SolidShader : IShader {
    TGAColor color;
    explicit SolidShader(TGAColor c) : color(c) {}
    std::pair<bool, TGAColor> fragment(const vec3) const override { return {false, color}; }
};

static int count_nonbg(const TGAImage& img, const TGAColor& bg) {
    int n = 0;
    for (int y = 0; y < img.height(); ++y)
        for (int x = 0; x < img.width(); ++x) {
            TGAColor c = img.get(x, y);
            if (c[0] != bg[0] || c[1] != bg[1] || c[2] != bg[2]) ++n;
        }
    return n;
}

int main() {
    std::cout << std::scientific << std::setprecision(4);

    // ---------------------------------------------------------------- A
    std::cout << "\n===== A. REAL obj/floor.obj through main.cpp's exact camera =====\n";
    std::cout << "camera eye=(-1,0,2) center=(0,0,0) up=(0,1,0); f=norm(eye-center)=sqrt(5)\n";
    std::cout << "viewport init_viewport(800/16,800/16,800*7/8,800*7/8) = (x=50,y=50,w=700,h=700)\n";
    lookat(vec3{-1, 0, 2}, vec3{0, 0, 0}, vec3{0, 1, 0});
    init_perspective(norm(vec3{-1, 0, 2}));
    init_viewport(800 / 16, 800 / 16, 800 * 7 / 8, 800 * 7 / 8);
    Model floor("obj/floor.obj");
    for (int f = 0; f < floor.nfaces(); ++f) {
        Triangle clip = {Perspective * (ModelView * floor.vert(f, 0)),
                         Perspective * (ModelView * floor.vert(f, 1)),
                         Perspective * (ModelView * floor.vert(f, 2))};
        std::cout << "\n-- floor face " << f << " (OBJ order "
                  << "v" << 1 + 0 << ".. as parsed) --\n";
        for (int k = 0; k < 3; ++k) {
            vec4 mv = ModelView * floor.vert(f, k);
            print_vec4(("model v" + std::to_string(k)).c_str(), floor.vert(f, k));
            print_vec4("eye (ModelView*v)", mv);
            print_vec4("clip (Perspective*eye)", clip[k]);
        }
        vec2 scr[3]; vec4 ndc[3];
        double det = screen_det(clip, scr, ndc);
        std::cout << std::fixed << std::setprecision(2);
        for (int k = 0; k < 3; ++k)
            std::cout << "    screen[" << k << "] = (" << scr[k].x << ", " << scr[k].y << ")\n";
        std::cout << std::scientific << std::setprecision(4)
                  << "    det(ABC) = " << det << "  -> " << decision(det) << "\n";
        vec3 N = cross(floor.vert(f, 1).xyz() - floor.vert(f, 0).xyz(),
                       floor.vert(f, 2).xyz() - floor.vert(f, 0).xyz());
        // The projection COP is the world-space eye (ModelView maps eye to
        // eye-space z=f and Perspective's w-row zero is the same point).
        vec3 to_eye = vec3{-1, 0, 2} - floor.vert(f, 0).xyz();
        std::cout << "    model-space geometric normal cross(e1,e2) = ("
                  << N.x << ", " << N.y << ", " << N.z << ")\n";
        std::cout << "    N . (eye - P0) = " << N * to_eye
                  << "  (>0 => ordered face is on the camera/front side)\n";
    }

    // ---------------------------------------------------------------- B
    std::cout << "\n===== B. Canonical sign chain: eye=(0,0,3), f=3, viewport(50,50,700,700) =====\n";
    lookat(vec3{0, 0, 3}, vec3{0, 0, 0}, vec3{0, 1, 0}); // ModelView == identity
    init_perspective(3.0);
    init_viewport(50, 50, 700, 700);
    std::cout << "lookat basis: n=normalize(eye-center)=(0,0,1), l=cross(up,n)=(1,0,0), m=cross(n,l)=(0,1,0)\n";

    struct Tri { const char* tag; vec3 p[3]; };
    Tri cases[] = {
        {"FRONT order A=(-1,-1,0) B=(1,-1,0) C=(-1,1,0)  [cross(e1,e2)=+Z toward camera]",
         {vec3{-1, -1, 0}, vec3{1, -1, 0}, vec3{-1, 1, 0}}},
        {"REVERSED order A=(-1,-1,0) C=(-1,1,0) B=(1,-1,0) [normal -Z away from camera]",
         {vec3{-1, -1, 0}, vec3{-1, 1, 0}, vec3{1, -1, 0}}},
    };
    for (const Tri& t : cases) {
        Triangle clip = {Perspective * vec4{t.p[0].x, t.p[0].y, t.p[0].z, 1.},
                         Perspective * vec4{t.p[1].x, t.p[1].y, t.p[1].z, 1.},
                         Perspective * vec4{t.p[2].x, t.p[2].y, t.p[2].z, 1.}};
        std::cout << "\n-- " << t.tag << " --\n";
        vec2 scr[3]; vec4 ndc[3];
        double det = screen_det(clip, scr, ndc);
        std::cout << std::fixed << std::setprecision(3);
        for (int k = 0; k < 3; ++k) {
            std::cout << "    ndc[" << k << "]=(" << ndc[k].x << "," << ndc[k].y << "," << ndc[k].z
                      << ")  screen[" << k << "]=(" << scr[k].x << "," << scr[k].y << ")\n";
        }
        vec3 N = cross(t.p[1] - t.p[0], t.p[2] - t.p[0]);
        double wprod = clip[0].w * clip[1].w * clip[2].w;
        vec3 Ccop{0, 0, 3}; // eye maps to eye-space z = f = 3, the pinhole COP
        double triple = N * (Ccop - t.p[0]);
        std::cout << std::scientific << std::setprecision(4)
                  << "    det(ABC)=" << det << " -> " << decision(det) << "\n"
                  << "    N=cross(e1,e2)=(" << N.x << "," << N.y << "," << N.z << ")"
                  << "  w0*w1*w2=" << wprod << "\n"
                  << "    identity check: sign(det) == sign( N.(Ccop-P0) / (w0w1w2) )\n"
                  << "    N.(Ccop-P0)=" << triple
                  << "  sign match: "
                  << ((det > 0) == (triple * wprod > 0) ? "YES" : "NO") << "\n";
    }

    // ---------------------------------------------------------------- C
    std::cout << "\n===== C. Cull predicate boundary inputs (ABC built exactly like our_gl.cpp:31) =====\n";
    auto predicate = [](double x0, double y0, double x1, double y1, double x2, double y2) {
        mat<3, 3> ABC = {{ {x0, y0, 1.}, {x1, y1, 1.}, {x2, y2, 1.} }};
        double d = ABC.det();
        std::cout << "    points (" << x0 << "," << y0 << ") (" << x1 << "," << y1
                  << ") (" << x2 << "," << y2 << ")  det=" << std::fixed << std::setprecision(6)
                  << d << "  -> " << decision(d) << "\n";
    };
    predicate(0, 0, 1, 0, 0, 1);       // det = +1 exactly: threshold boundary, kept
    predicate(0, 0, 1, 0, 0, 0.5);     // det = +0.5: valid front sliver below 1 px^2
    predicate(0, 0, 1, 0, 0, -1);      // det = -1: backface boundary
    predicate(100, 100, 200, 100, 100, 200);  // CCW in x-right/y-up -> front
    predicate(100, 100, 100, 200, 200, 100);  // CW -> back
    std::cout << "    Note: det is the SIGNED DOUBLED area in *screen pixel* units;\n"
                 "          the `<1` threshold is therefore scale/viewport dependent.\n";

    // ---------------------------------------------------------------- D
    std::cout << "\n===== D. Asymmetric viewport: sign invariance vs the Y-flip mistake =====\n";
    // Same canonical FRONT clip as section B (camera eye=(0,0,3)).
    Triangle front_clip = {Perspective * vec4{-1, -1, 0, 1.},
                          Perspective * vec4{1, -1, 0, 1.},
                          Perspective * vec4{-1, 1, 0, 1.}};
    const TGAColor bg{177, 195, 209, 255};
    const TGAColor fg{0, 0, 255, 255}; // BGRA red

    // D1: asymmetric strip viewport, repo-standard matrix (positive Y scale,
    // y = BOTTOM edge in y-up screen space).
    init_viewport(0, 0, 800, 200);
    init_zbuffer(800, 800);
    TGAImage img1(800, 800, TGAImage::RGB, bg);
    {
        vec2 scr[3]; vec4 ndc[3];
        double det = screen_det(front_clip, scr, ndc);
        std::cout << "\n-- D1 init_viewport(x=0,y=0,w=800,h=200), standard +h/2 Y row --\n"
                  << std::fixed << std::setprecision(2);
        for (int k = 0; k < 3; ++k)
            std::cout << "    screen[" << k << "]=(" << scr[k].x << ", " << scr[k].y << ")\n";
        std::cout << std::scientific << std::setprecision(4)
                  << "    det=" << det << " -> " << decision(det) << "\n";
        SolidShader sh(fg);
        rasterize(front_clip, sh, img1);
        int n = count_nonbg(img1, bg);
        std::cout << "    REAL rasterize() wrote " << n << " non-background pixels\n";
        img1.write_tga_file("diag/asym_std.tga");
        std::cout << "    wrote diag/asym_std.tga (descriptor 0x00 = bottom-left origin)\n";
    }

    // D2: the common "top-left image origin" adaptation: negate the Y scale.
    // Mapping ndc.y=+1 -> row y (top), ndc.y=-1 -> y+h :
    //   sy = -(h/2)*ndc.y + (y + h/2)
    init_zbuffer(800, 800);
    TGAImage img2(800, 800, TGAImage::RGB, bg);
    Viewport = mat<4, 4>{{{400., 0, 0, 400.},          // w/2=400, x+w/2=400
                          {0, -100., 0, 100.},         // -(h/2)=-100, y+h/2=100  <-- SIGN FLIP
                          {0, 0, 1, 0},
                          {0, 0, 0, 1}}};
    {
        vec2 scr[3]; vec4 ndc[3];
        double det = screen_det(front_clip, scr, ndc);
        std::cout << "\n-- D2 SAME viewport rect but Y row negated (y-down/top-left matrix) --\n"
                  << std::fixed << std::setprecision(2);
        for (int k = 0; k < 3; ++k)
            std::cout << "    screen[" << k << "]=(" << scr[k].x << ", " << scr[k].y << ")\n";
        std::cout << std::scientific << std::setprecision(4)
                  << "    det=" << det << " -> " << decision(det) << "\n";
        SolidShader sh(fg);
        rasterize(front_clip, sh, img2);
        int n = count_nonbg(img2, bg);
        std::cout << "    REAL rasterize() wrote " << n << " non-background pixels\n";
        img2.write_tga_file("diag/asym_flipy.tga");
        std::cout << "    wrote diag/asym_flipy.tga\n";
    }

    // D3: a different asymmetric rect, standard matrix -> sign must stay positive.
    init_viewport(100, 50, 600, 400);
    {
        vec2 scr[3]; vec4 ndc[3];
        double det = screen_det(front_clip, scr, ndc);
        std::cout << "\n-- D3 init_viewport(x=100,y=50,w=600,h=400), standard matrix --\n"
                  << std::fixed << std::setprecision(2);
        for (int k = 0; k < 3; ++k)
            std::cout << "    screen[" << k << "]=(" << scr[k].x << ", " << scr[k].y << ")\n";
        std::cout << std::scientific << std::setprecision(4)
                  << "    det=" << det << " -> " << decision(det)
                  << "   (positive offset/non-square scale changes magnitude only)\n";
    }

    // ---------------------------------------------------------------- E
    std::cout << "\n===== E. Boundary hazard: triangle crossing the projection COP (w changes sign) =====\n";
    lookat(vec3{0, 0, 3}, vec3{0, 0, 0}, vec3{0, 1, 0});
    init_perspective(3.0);
    init_viewport(50, 50, 700, 700);
    Triangle cross_clip = {Perspective * vec4{-1, -1, 0, 1.},
                           Perspective * vec4{1, -1, 0, 1.},
                           Perspective * vec4{0, 1, 4, 1.}}; // C is behind COP z=f=3
    {
        vec2 scr[3]; vec4 ndc[3];
        double det = screen_det(cross_clip, scr, ndc);
        std::cout << std::fixed << std::setprecision(3);
        for (int k = 0; k < 3; ++k)
            std::cout << "    v" << k << " clip.w=" << cross_clip[k].w
                      << "  ndc=(" << ndc[k].x << "," << ndc[k].y << ")"
                      << "  screen=(" << scr[k].x << "," << scr[k].y << ")\n";
        vec3 P0{-1, -1, 0}, P1{1, -1, 0}, P2{0, 1, 4};
        vec3 N = cross(P1 - P0, P2 - P0);
        double triple = N * (vec3{0, 0, 3} - P0);
        std::cout << std::scientific << std::setprecision(4)
                  << "    geometric N.(COP-P0)=" << triple << " (>0 => front side)\n"
                  << "    w0w1w2=" << cross_clip[0].w * cross_clip[1].w * cross_clip[2].w
                  << " (<0 flips the projective orientation)\n"
                  << "    det(ABC)=" << det << " -> " << decision(det)
                  << "   <-- front-facing triangle mis-culled because the renderer has no near clipping\n";
    }

    std::cout << "\nDone. Artifacts: diag/asym_std.tga, diag/asym_flipy.tga\n";
    return 0;
}
