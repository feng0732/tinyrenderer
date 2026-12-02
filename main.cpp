#include "our_gl.h"
#include "model.h"

#include <cstdlib>

extern mat<4,4> ModelView, Perspective; // "OpenGL" state matrices and
extern std::vector<double> zbuffer;     // the depth buffer

// Optional depth quantization configuration, selected through environment
// variables so the default render path is unchanged:
//   TR_DEPTH_QUANT=1            enable bucket quantization (default: off = exact double depth)
//   TR_DEPTH_LEVELS=N            number of buckets (default 65536; ignored if TR_DEPTH_BITS is set)
//   TR_DEPTH_BITS=N              use 2^N buckets (1..62)
//   TR_DEPTH_MIN=D TR_DEPTH_MAX=D  quantization range (defaults -1.0 / 2.0, covering the scene depths)
//   TR_DEPTH_POLICY=first|last   equal-bucket retention policy (default: first, legacy behaviour)
static DepthConfig depth_config_from_env() {
    const char *enable = std::getenv("TR_DEPTH_QUANT");
    if (!enable || !(enable[0] == '1' || enable[0] == 't' || enable[0] == 'T' || enable[0] == 'y' || enable[0] == 'Y'))
        return DepthConfig::exact();

    std::uint64_t levels = 65536;
    if (const char *bits = std::getenv("TR_DEPTH_BITS")) {
        const int b = std::atoi(bits);
        if (b >= 1 && b <= 62) levels = std::uint64_t{1} << b;
    } else if (const char *lv = std::getenv("TR_DEPTH_LEVELS")) {
        const long long n = std::atoll(lv);
        if (n >= 2) levels = static_cast<std::uint64_t>(n);
    }
    double dmin = -1.0, dmax = 2.0;
    if (const char *v = std::getenv("TR_DEPTH_MIN")) dmin = std::atof(v);
    if (const char *v = std::getenv("TR_DEPTH_MAX")) dmax = std::atof(v);
    DepthEqualPolicy policy = DepthEqualPolicy::KeepFirst;
    if (const char *p = std::getenv("TR_DEPTH_POLICY"); p && (p[0] == 'l' || p[0] == 'L'))
        policy = DepthEqualPolicy::KeepLast;

    DepthConfig cfg = DepthConfig::buckets(levels, dmin, dmax, policy);
    if (!cfg.valid()) {
        std::cerr << "Invalid TR_DEPTH_* configuration, falling back to exact depth" << std::endl;
        return DepthConfig::exact();
    }
    std::cerr << "Depth quantization enabled: levels=" << levels
              << " range=[" << dmin << ", " << dmax << "]"
              << " equal-policy=" << (policy == DepthEqualPolicy::KeepFirst ? "keep-first" : "keep-last")
              << std::endl;
    return cfg;
}

struct PhongShader : IShader {
    const Model &model;
    vec4 l;              // light direction in eye coordinates
    vec2  varying_uv[3]; // triangle uv coordinates, written by the vertex shader, read by the fragment shader
    vec4 varying_nrm[3]; // normal per vertex to be interpolated by the fragment shader
    vec4 tri[3];         // triangle in view coordinates

    PhongShader(const vec3 light, const Model &m) : model(m) {
        l = normalized((ModelView*vec4{light.x, light.y, light.z, 0.})); // transform the light vector to view coordinates
    }

    virtual vec4 vertex(const int face, const int vert) {
        varying_uv[vert]  = model.uv(face, vert);
        varying_nrm[vert] = ModelView.invert_transpose() * model.normal(face, vert);
        vec4 gl_Position = ModelView * model.vert(face, vert);
        tri[vert] = gl_Position;
        return Perspective * gl_Position;                         // in clip coordinates
    }

    virtual std::pair<bool,TGAColor> fragment(const vec3 bar) const {
        mat<2,4> E = { tri[1]-tri[0], tri[2]-tri[0] };
        mat<2,2> U = { varying_uv[1]-varying_uv[0], varying_uv[2]-varying_uv[0] };
        mat<2,4> T = U.invert() * E;
        mat<4,4> D = {normalized(T[0]),  // tangent vector
                      normalized(T[1]),  // bitangent vector
                      normalized(varying_nrm[0]*bar[0] + varying_nrm[1]*bar[1] + varying_nrm[2]*bar[2]), // interpolated normal
                      {0,0,0,1}}; // Darboux frame
        vec2 uv = varying_uv[0] * bar[0] + varying_uv[1] * bar[1] + varying_uv[2] * bar[2];
        vec4 n = normalized(D.transpose() * model.normal(uv));
        vec4 r = normalized(n * (n * l)*2 - l);                   // reflected light direction
        double ambient  = .4;                                     // ambient light intensity
        double diffuse  = 1.*std::max(0., n * l);                 // diffuse light intensity
        double specular = (.5+2.*sample2D(model.specular(), uv)[0]/255.) * std::pow(std::max(r.z, 0.), 35);  // specular intensity, note that the camera lies on the z-axis (in eye coordinates), therefore simple r.z, since (0,0,1)*(r.x, r.y, r.z) = r.z
        TGAColor gl_FragColor = sample2D(model.diffuse(), uv);
        for (int channel : {0,1,2})
            gl_FragColor[channel] = std::min<int>(255, gl_FragColor[channel]*(ambient + diffuse + specular));
        return {false, gl_FragColor};                             // do not discard the pixel
    }
};

int main(int argc, char** argv) {
    if (argc < 2) {
        std::cerr << "Usage: " << argv[0] << " obj/model.obj" << std::endl;
        return 1;
    }

    constexpr int width  = 800;      // output image size
    constexpr int height = 800;
    constexpr vec3  light{ 1, 1, 1}; // light source
    constexpr vec3    eye{-1, 0, 2}; // camera position
    constexpr vec3 center{ 0, 0, 0}; // camera direction
    constexpr vec3     up{ 0, 1, 0}; // camera up vector

    lookat(eye, center, up);                                   // build the ModelView   matrix
    init_perspective(norm(eye-center));                        // build the Perspective matrix
    init_viewport(width/16, height/16, width*7/8, height*7/8); // build the Viewport    matrix
    set_depth_config(depth_config_from_env());                 // depth quantization / equality rule (default: legacy exact)
    init_zbuffer(width, height);
    TGAImage framebuffer(width, height, TGAImage::RGB, {177, 195, 209, 255});

    for (int m=1; m<argc; m++) {                    // iterate through all input objects
        Model model(argv[m]);                       // load the data
        PhongShader shader(light, model);
        for (int f=0; f<model.nfaces(); f++) {      // iterate through all facets
            Triangle clip = { shader.vertex(f, 0),  // assemble the primitive
                              shader.vertex(f, 1),
                              shader.vertex(f, 2) };
            rasterize(clip, shader, framebuffer);   // rasterize the primitive
        }
    }

    framebuffer.write_tga_file("framebuffer.tga");
    return 0;
}

