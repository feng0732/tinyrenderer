# Software rendering in 500 lines of bare C++

The code itself is of little interest. Check the course notes:
1. [Introduction](https://haqr.eu/tinyrenderer/)
2. [Bresenham’s line drawing algorithm](https://haqr.eu/tinyrenderer/bresenham/)
3. [Triangle rasterization](https://haqr.eu/tinyrenderer/rasterization/)
4. [Primer on barycentric coordinates](https://haqr.eu/tinyrenderer/barycentric/)
5. [Hidden faces removal](https://haqr.eu/tinyrenderer/z-buffer/)
6. [A crude (but simple) approach to camera handling](https://haqr.eu/tinyrenderer/camera-naive/)
7. [Better camera handling](https://haqr.eu/tinyrenderer/camera/)
8. [Shading](https://haqr.eu/tinyrenderer/shading/)
9. [More data!](https://haqr.eu/tinyrenderer/textures/)
10. [Tangent space normal mapping](https://haqr.eu/tinyrenderer/tangent/)
11. [Shadow mapping](https://haqr.eu/tinyrenderer/shadow/)
12. [Indirect lighting](https://haqr.eu/tinyrenderer/ssao/)
13. [Bonus: toon shading](https://haqr.eu/tinyrenderer/toon/)
14. [Afterword](https://haqr.eu/tinyrenderer/afterword/)

In this series of articles, I aim to demonstrate how OpenGL, Vulkan, Metal, and DirectX work by writing a simplified clone from scratch.
Surprisingly, many people struggle with the initial hurdle of learning a 3D graphics API.
To help with this, I have prepared a short series of lectures, after which my students are able to produce quite capable renderers.

The task is as follows: using no third-party libraries (especially graphics-related ones), we will generate an image like this:

![](https://haqr.eu/tinyrenderer/home/africanhead.png)

_Warning: This is a training material that loosely follows the structure of modern 3D graphics libraries.
It is a **software renderer**.
**I do not intend to show how to write GPU applications — I want to show how they work.**
I firmly believe that understanding this is essential for writing efficient applications using 3D libraries._

## The starting point

The final code consists of about 500 lines.
My students typically require 10 to 20 hours of programming to start producing such renderers.
The input is a 3D model composed of a triangulated mesh and textures.
The output is a rendering.
There is no graphical interface, the program simply generates an image.

To minimize external dependencies, I provide my students with a single class for handling [TGA](http://en.wikipedia.org/wiki/Truevision_TGA) files —
one of the simplest formats supporting RGB, RGBA, and grayscale images.
This serves as our foundation for image manipulation.
At the beginning, the only available functionality (besides loading and saving images) is the ability to set the color of a single pixel.

There are no built-in functions for drawing line segments or triangles — we will implement all of this manually.
While I provide my own source code, written alongside my students, I do not recommend using it directly, as doing the work yourself is essential to understanding the concepts.
The complete code is available on [github](https://github.com/ssloy/tinyrenderer), and you can find the initial source code I provide to my students [here](https://github.com/ssloy/tinyrenderer/tree/706b2dfecff65daeb93de568ee2c2bd87f277860).
Behold, here is the starting point:

```cpp
#include "tgaimage.h"

constexpr TGAColor white   = {255, 255, 255, 255}; // attention, BGRA order
constexpr TGAColor green   = {  0, 255,   0, 255};
constexpr TGAColor red     = {  0,   0, 255, 255};
constexpr TGAColor blue    = {255, 128,  64, 255};
constexpr TGAColor yellow  = {  0, 200, 255, 255};

int main(int argc, char** argv) {
    constexpr int width  = 64; 
    constexpr int height = 64; 
    TGAImage framebuffer(width, height, TGAImage::RGB);

    int ax =  7, ay =  3;  
    int bx = 12, by = 37; 
    int cx = 62, cy = 53; 

    framebuffer.set(ax, ay, white);
    framebuffer.set(bx, by, white);
    framebuffer.set(cx, cy, white);

    framebuffer.write_tga_file("framebuffer.tga");
    return 0;
}
```

It produces the 64x64 image `framebuffer.tga`, here I scaled it for better readability:

![](https://haqr.eu/tinyrenderer/bresenham/bresenham0.png)


## Teaser: few examples made with the renderer

![](https://haqr.eu/tinyrenderer/home/demon.png)

![](https://haqr.eu/tinyrenderer/home/diablo-glow.png)

![](https://haqr.eu/tinyrenderer/home/boggie.png)

![](https://haqr.eu/tinyrenderer/home/diablo-ssao.png)

## Compilation

```sh
git clone https://github.com/ssloy/tinyrenderer.git &&
cd tinyrenderer &&
cmake -Bbuild &&
cmake --build build -j &&
build/tinyrenderer obj/diablo3_pose/diablo3_pose.obj obj/floor.obj
```
The rendered image is saved to `framebuffer.tga`.

## Depth buffer quantization and equal-depth rules

The depth pipeline lives in `depth.h` (header-only, C++20) and is wired into
`rasterize()` in `our_gl.cpp`.  The historical behaviour is preserved exactly:
with no configuration the depth buffer is still a `std::vector<double>`
cleared to `-1000.0`, the depth test is the original `if (z <= zbuffer[i])
continue;` predicate (first fragment at an equal depth is retained), and the
rendered TGA is byte-identical to the unmodified program.

Quantization is opt-in through `DepthConfig`:

```cpp
#include "our_gl.h"

// 256 buckets over the scene depth range [-1, 2]; equal buckets follow the
// explicit retention policy.
DepthConfig cfg = DepthConfig::buckets(256, /*min_depth=*/-1.0, /*max_depth=*/2.0,
                                       DepthEqualPolicy::KeepFirst);
// or DepthConfig::bit_depth(16, -1.0, 2.0, ...) for 65536 buckets
set_depth_config(cfg);
init_zbuffer(width, height);          // or init_zbuffer(w, h, cfg)
```

* `levels == 0` — legacy exact `double` depth path (default).
* `levels > 0` — depths are clamped to `[min_depth, max_depth]` and mapped to
  canonical integer bucket codes in `[0, levels-1]`.  Bucket assignment is
  monotone with stable canonical boundaries; a floor guess is corrected with
  direct comparisons against the canonical boundary doubles, so boundary
  results do not depend on the arithmetic order used to produce a depth.
* `DepthEqualPolicy::KeepFirst` (default, matches the legacy rule) — the first
  fragment written to a pixel wins for bit-exact equal depths in exact mode
  and for same-bucket depths in quantized mode.
* `DepthEqualPolicy::KeepLast` — a later equal-depth fragment replaces it.

All ordering and equality decisions use the integer bucket codes
(`DepthBuffer::passes/commit`); the legacy global `zbuffer` vector is kept in
sync as a mirror of the canonical stored depths.  The core routines
(`depth_bucket_index`, `depth_quantize`, `depth_compare`, `depth_equal`,
`DepthBuffer`) are also usable standalone.  FMA contraction and fast-math
reassociation are disabled for this header via compiler pragmas, and
finiteness/NaN checks use IEEE bit patterns, so decisions are identical under
`-O0`/`-O2`/`-O3`/`-ffast-math` and across gcc and clang.

The demo executable can exercise the feature without code changes:

```sh
TR_DEPTH_QUANT=1 TR_DEPTH_LEVELS=256 TR_DEPTH_MIN=-1 TR_DEPTH_MAX=2 \
  build/tinyrenderer obj/african_head/african_head.obj
TR_DEPTH_QUANT=1 TR_DEPTH_BITS=16 TR_DEPTH_POLICY=last \
  build/tinyrenderer obj/diablo3_pose/diablo3_pose.obj obj/floor.obj
```

`TR_DEPTH_POLICY` is `first` (default) or `last`.  Unset/`0`
`TR_DEPTH_QUANT` keeps the exact legacy path.

### Tests

`tests/test_depth.cpp` is a dependency-free assertion suite covering min/max
depth and clamping, monotonicity over dense sweeps, adjacent buckets, exact
equality and both retention policies, floating-point rounding boundaries
(including the `0.3` vs `0.1+0.2` grid-boundary case), and end-to-end
`rasterize()` integration with synthetic triangles, shaders, discard and the
`zbuffer` mirror, plus a bit-for-bit check of the legacy predicate.

```sh
cmake -Bbuild && cmake --build build -j
ctest --test-dir build --output-on-failure          # depth_tests + flag matrix
# Cross-compiler / cross-flag determinism matrix (builds gcc/clang at
# -O0/-O2/-O3/-ffast-math and diffs the canonical decision trace):
bash tests/check_flags.sh
```
