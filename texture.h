#pragma once
// Texture sampling utilities: coordinate wrap conventions, nearest-neighbour
// sampling that never indexes outside the texture, and a small mipmap chain
// with screen-space LOD selection.
//
// Coordinate convention (kept identical to the historical IShader::sample2D
// mapping): a normalized coordinate u addresses texel index trunc(u * width)
// for u >= 0, i.e. u in [0,1) maps to texels 0 .. width-1 and u == 1 is the
// first coordinate of the next tiling period.  Wrap is applied to the final
// sampled coordinate only.  Vertex UVs must be perspective-correct interpolated
// (see perspective_correct_barycentric()) *before* reaching this sampler;
// wrapping vertex UVs ahead of interpolation would interpolate across wrap
// seams and make adjacent triangles disagree along shared edges.

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

#include "tgaimage.h"

// Texture coordinate wrap modes.  Repeat is the established tiling convention
// for the renderer's UV coordinates (negative UVs and exact integer boundaries
// wrap back into the texture instead of reading outside data).
enum class WrapMode {
    Repeat,       // GL_REPEAT / wrap: periodic tiling, u = fract(u); exact integers map to 0
    ClampToEdge,  // GL_CLAMP_TO_EDGE: coordinates are clamped to [0,1]; u == 1 maps to the last texel
    MirrorRepeat  // GL_MIRRORED_REPEAT: triangle-wave mirroring, period 2 in UV space
};

// Map a normalized coordinate to a value in [0,1] suitable for the legacy
// index mapping.  For WrapMode::Repeat the result is in [0,1) (an exact
// integer coordinate becomes 0, so u == 1 and u == 0 sample the same texel).
inline double wrap_unit_coordinate(const double u, const WrapMode mode) {
    switch (mode) {
        case WrapMode::ClampToEdge:
            return std::max(0.0, std::min(1.0, u));
        case WrapMode::MirrorRepeat: {
            // Triangle wave with period 2, computed via floor() only (no
            // conversion of huge doubles to integer types).
            const double t = u - 2.0 * std::floor(u / 2.0); // t in [0, 2)
            return t <= 1.0 ? t : 2.0 - t;                  // m in [0, 1]
        }
        case WrapMode::Repeat:
        default:
            return u - std::floor(u);                       // fract(u) in [0, 1)
    }
}

// Convert a wrapped unit coordinate in [0,1] to a guaranteed in-range texel
// index for a texture of the given size.  The mapping matches the historical
// `static_cast<int>(uv * size)` truncation for non-negative coordinates.
inline int unit_to_texel_index(const double uv01, const int size) {
    if (size <= 0) return 0;
    if (!std::isfinite(uv01)) return 0;
    const double scaled = uv01 * static_cast<double>(size);
    if (scaled <= 0.0) return 0;
    if (scaled >= static_cast<double>(size)) return size - 1;
    return static_cast<int>(scaled); // 0 < scaled < size, so the cast is in range
}

// Full wrap-aware nearest-neighbour sampler.  Every call lands on a valid
// texel of `img`; out-of-range coordinates are resolved through `mode`
// (default Repeat) and never reach TGAImage::get with an out-of-range index.
inline TGAColor sample_texture(const TGAImage &img, const double u, const double v,
                               const WrapMode mode = WrapMode::Repeat) {
    if (img.width() <= 0 || img.height() <= 0) return TGAColor{};
    const int x = unit_to_texel_index(wrap_unit_coordinate(u, mode), img.width());
    const int y = unit_to_texel_index(wrap_unit_coordinate(v, mode), img.height());
    return img.get(x, y);
}

// ---- Mipmap chain ---------------------------------------------------------

// A simple box-filtered mipmap chain built from a TGAImage.  Level 0 is the
// source image; each next level halves the dimensions (ceil division) and
// averages the corresponding up-to-2x2 source block (edge texels are
// duplicated when a dimension is odd).  All channels of every supported TGA
// format (grayscale/RGB/RGBA) are preserved.
struct MipmapChain {
    std::vector<TGAImage> levels;

    MipmapChain() = default;
    explicit MipmapChain(const TGAImage &base) { build(base); }

    void build(const TGAImage &base) {
        levels.clear();
        if (base.width() <= 0 || base.height() <= 0) return;
        levels.push_back(base);

        int w = base.width();
        int h = base.height();
        const int bpp = base.get(0, 0).bytespp;
        while (w > 1 || h > 1) {
            const int nw = std::max(1, (w + 1) / 2);
            const int nh = std::max(1, (h + 1) / 2);
            TGAImage next(nw, nh, bpp, TGAColor{0, 0, 0, 0});
            for (int j = 0; j < nh; ++j) {
                for (int i = 0; i < nw; ++i) {
                    const int x0 = 2 * i;
                    const int y0 = 2 * j;
                    const int x1 = std::min(x0 + 1, w - 1);
                    const int y1 = std::min(y0 + 1, h - 1);
                    std::uint32_t sum[4] = {0, 0, 0, 0};
                    const int xs[2] = {x0, x1};
                    const int ys[2] = {y0, y1};
                    for (int yy = 0; yy < 2; ++yy)
                        for (int xx = 0; xx < 2; ++xx) {
                            const TGAColor c = levels.back().get(xs[xx], ys[yy]);
                            for (int ch = 0; ch < bpp; ++ch) sum[ch] += c[ch];
                        }
                    TGAColor avg{0, 0, 0, 0, static_cast<std::uint8_t>(bpp)};
                    for (int ch = 0; ch < bpp; ++ch) avg[ch] =
                        static_cast<std::uint8_t>(sum[ch] / 4u);
                    next.set(i, j, avg);
                }
            }
            levels.push_back(std::move(next));
            w = nw;
            h = nh;
        }
    }

    int level_count() const { return static_cast<int>(levels.size()); }

    const TGAImage &level(const int l) const {
        if (levels.empty()) {
            static const TGAImage empty_level; // valid empty image for out-of-chain queries
            return empty_level;
        }
        const int last = level_count() - 1;
        return levels[std::max(0, std::min(l, last))];
    }
};

// LOD (level-of-detail) in mip levels from a texel footprint: the largest
// absolute UV derivative scaled to texel units.  A footprint of 1 texel or
// less selects level 0; footprint 2 -> lod 1; footprint 4 -> lod 2, etc.
inline double mip_lod_from_footprint(const double footprint_texels) {
    return std::log2(std::max(1.0, footprint_texels));
}

// Select the nearest lower mip level for a continuous LOD, clamped to the
// chain's available range.  Exact integer LOD values select that level
// (lod == 1.0 -> level 1), which makes cross-level boundary behaviour exact.
inline int select_mip_level(const double lod, const int max_level) {
    if (max_level <= 0) return 0;
    if (std::isnan(lod) || lod <= 0.0) return 0;        // NaN / negative -> base level
    if (!std::isfinite(lod) || lod >= static_cast<double>(max_level))
        return max_level;                                // +Inf / beyond chain -> coarsest
    return static_cast<int>(std::floor(lod)); // 0 <= floor(lod) < max_level
}

// Compute the texel-space footprint from screen-space UV derivatives
// (dU/dx, dV/dx, dU/dy, dV/dy, where x/y are screen pixels).
inline double uv_texel_footprint(const double dudx, const double dvdx,
                                 const double dudy, const double dvdy,
                                 const int tex_w, const int tex_h) {
    return std::max({1.0,
                     std::abs(dudx) * tex_w, std::abs(dudy) * tex_w,
                     std::abs(dvdx) * tex_h, std::abs(dvdy) * tex_h});
}

// Convenience: select a mip level directly from screen-space derivatives.
inline int select_mip_level_from_derivatives(const double dudx, const double dvdx,
                                             const double dudy, const double dvdy,
                                             const int tex_w, const int tex_h,
                                             const int max_level) {
    return select_mip_level(mip_lod_from_footprint(
                                uv_texel_footprint(dudx, dvdx, dudy, dvdy, tex_w, tex_h)),
                            max_level);
}

// Sample a chosen mip level with the given wrap convention.  Wrap is applied
// per level after LOD selection, so negative/boundary UVs are safe on every
// mip and selection is independent of coordinate wrapping.
inline TGAColor sample_mip(const MipmapChain &chain, const double u, const double v,
                           const double lod, const WrapMode mode = WrapMode::Repeat) {
    if (chain.level_count() == 0) return TGAColor{};
    const int l = select_mip_level(lod, chain.level_count() - 1);
    return sample_texture(chain.level(l), u, v, mode);
}
