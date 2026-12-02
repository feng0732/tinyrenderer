#pragma once

// Depth quantization and unified equal-depth resolution for the tiny renderer.
//
// Depth convention (unchanged from the original renderer): larger depth means
// closer to the camera.  The depth buffer therefore keeps the largest accepted
// depth and a fragment is rejected when its depth is not greater than the
// stored one.
//
// This header is the single source of truth for:
//   * mapping a continuous depth to a discrete, monotonically ordered bucket
//     (quantization), including deterministic min/max clamping;
//   * comparing two depths under the configured quantization;
//   * resolving the exact-equal / same-bucket retention policy;
//   * the stateful DepthBuffer used by the rasterizer and by tests.
//
// The implementation uses only integer bucket codes for every equality and
// ordering decision.  Bucket boundaries are canonical doubles produced by one
// expression order, and the final bucket assignment is corrected with direct
// floating-point comparisons against those canonical boundaries, so the result
// does not depend on how a boundary value was computed (rounding order) or on
// compiler optimization / fast-math options.

#include <cassert>
#include <algorithm>
#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <utility>
#include <vector>

// Keep the canonical floating-point arithmetic deterministic across compile
// options: disable FMA contraction and fast-math reassociation for the code in
// this header even when the surrounding translation unit is built with
// -ffast-math / -march=native.  The bucket decisions themselves only depend on
// integer codes and direct double comparisons.
#if defined(__clang__)
#pragma clang fp contract(off)
#pragma clang fp reassociate(off)
#elif defined(__GNUC__)
#pragma GCC push_options
#pragma GCC optimize("no-fast-math")
#pragma GCC optimize("fp-contract=off")
#endif

namespace depth_detail {

constexpr double kLegacyClearDepth = -1000.0; // historical z-buffer clear value

constexpr std::uint64_t kExponentMask = 0x7FF0000000000000ULL;
constexpr std::uint64_t kMantissaMask = 0x000FFFFFFFFFFFFFULL;

inline double cast_levels(const std::uint64_t levels) noexcept {
    return static_cast<double>(levels);
}

// Bit-level finiteness test: the IEEE-754 exponent field is all ones exactly
// for NaN and infinities.  Unlike std::isfinite this cannot be folded by
// -ffinite-math-only / -ffast-math, so configuration validation and the NaN
// depth rule behave identically under every compile option.
inline bool is_finite_depth(const double v) noexcept {
    return (std::bit_cast<std::uint64_t>(v) & kExponentMask) != kExponentMask;
}

inline bool is_nan_depth(const double v) noexcept {
    const std::uint64_t bits = std::bit_cast<std::uint64_t>(v);
    return (bits & kExponentMask) == kExponentMask && (bits & kMantissaMask) != 0;
}

} // namespace depth_detail

// Policy used when an incoming fragment and the stored fragment have the same
// depth under the active rule (bit-exact equal in the unquantized path, or the
// same quantized bucket).
enum class DepthEqualPolicy : int {
    KeepFirst = 0, // the first fragment written to a pixel is retained; later
                   // equal-depth fragments are discarded.  This is exactly the
                   // historical behaviour of `if (z <= zbuffer[i]) continue;`.
    KeepLast  = 1  // the later equal-depth fragment replaces the earlier one.
};

// Configuration of the depth subsystem.
//
// levels == 0 selects the legacy unquantized path: depths are stored and
// compared as raw double values and results are bit-identical to the original
// renderer.  levels > 0 divides [min_depth, max_depth] into `levels` buckets.
struct DepthConfig {
    double min_depth = depth_detail::kLegacyClearDepth; // far endpoint (inclusive)
    double max_depth =  1000.0;                          // near endpoint (inclusive), > min_depth
    std::uint64_t levels = 0;                           // 0 = quantization disabled
    DepthEqualPolicy equal_policy = DepthEqualPolicy::KeepFirst;

    constexpr bool quantized() const noexcept { return levels != 0; }

    // A configuration is usable when the range is finite and non-empty and a
    // quantized grid has at least two buckets.
    bool valid() const noexcept {
        if (!depth_detail::is_finite_depth(min_depth) ||
            !depth_detail::is_finite_depth(max_depth)) return false;
        if (!(max_depth > min_depth)) return false;
        if (levels == 0) return true;
        return levels >= 2;
    }

    // Legacy compatibility configuration: raw double depth, first-writer-wins.
    static DepthConfig exact(const DepthEqualPolicy policy = DepthEqualPolicy::KeepFirst) {
        DepthConfig cfg;
        cfg.levels = 0;
        cfg.equal_policy = policy;
        return cfg;
    }

    // Quantized configuration over an explicit depth range.
    static DepthConfig buckets(const std::uint64_t level_count,
                                const double min_depth, const double max_depth,
                                const DepthEqualPolicy policy = DepthEqualPolicy::KeepFirst) {
        DepthConfig cfg;
        cfg.min_depth = min_depth;
        cfg.max_depth = max_depth;
        cfg.levels = level_count;
        cfg.equal_policy = policy;
        return cfg;
    }

    // Quantized configuration with 2^bit_depth buckets (typical fixed-point
    // depth precision, e.g. bit_depth=16 -> 65536 buckets).
    static DepthConfig bit_depth(const int bits,
                                 const double min_depth, const double max_depth,
                                 const DepthEqualPolicy policy = DepthEqualPolicy::KeepFirst) {
        assert(bits >= 1 && bits <= 62);
        return buckets(std::uint64_t{1} << bits, min_depth, max_depth, policy);
    }
};

namespace depth_detail {

inline double grid_step(const DepthConfig& cfg) noexcept {
    return (cfg.max_depth - cfg.min_depth) / cast_levels(cfg.levels);
}

} // namespace depth_detail

// Canonical lower boundary of bucket `bucket`: b_k = min + k * step, with
// b_0 == min and b_levels == max exactly.  Bucket k covers the half-open
// interval [b_k, b_{k+1}) except the last bucket, which also includes max.
inline double depth_grid_boundary(const std::int64_t bucket, const DepthConfig& cfg) noexcept {
    if (!cfg.quantized()) return cfg.min_depth;
    const std::int64_t last = static_cast<std::int64_t>(cfg.levels) - 1;
    if (bucket <= 0) return cfg.min_depth;
    if (bucket >= last + 1) return cfg.max_depth; // force the top endpoint to be exactly max
    return cfg.min_depth + static_cast<double>(bucket) * depth_detail::grid_step(cfg);
}

// Map a continuous depth to its canonical bucket index in [0, levels-1].
//
// The mapping is non-decreasing (monotone) and clamps out-of-range and
// non-finite input to the endpoint buckets.  The floor guess is corrected with
// direct comparisons against the canonical boundaries, so a boundary value
// always belongs to the bucket whose lower edge it is, independent of the
// arithmetic order used to produce the value.
inline std::int64_t depth_bucket_index(const double z, const DepthConfig& cfg) noexcept {
    if (!cfg.quantized()) return 0;
    const std::int64_t last = static_cast<std::int64_t>(cfg.levels) - 1;

    // Explicit, compiler-independent handling of non-finite / endpoint input.
    if (depth_detail::is_nan_depth(z)) return 0;         // NaN is deterministically treated as far
    if (z <= cfg.min_depth) return 0;            // -inf and everything at/below the far end
    if (z >= cfg.max_depth) return last;         // +inf and everything at/above the near end

    const double step = depth_detail::grid_step(cfg); // canonical grid width, computed once
    // Canonical boundary b_k = min + k*step, with the top endpoint forced to max.
    auto boundary = [&](const std::int64_t k) -> double {
        if (k <= 0) return cfg.min_depth;
        if (k >= last + 1) return cfg.max_depth;
        return cfg.min_depth + static_cast<double>(k) * step;
    };

    double q = (z - cfg.min_depth) / step;       // canonical grid coordinate
    std::int64_t k = static_cast<std::int64_t>(std::floor(q));
    if (k < 0) k = 0;
    if (k > last) k = last;

    // Correct one-ULP floor guesses with direct comparisons against the
    // canonical boundaries (comparisons are exact IEEE operations).
    while (k < last && z >= boundary(k + 1)) ++k; // upper edge belongs to the next bucket
    while (k > 0 && z < boundary(k)) --k;         // below this bucket's lower edge
    return k;
}

// Canonical stored depth for an incoming fragment: the lower boundary of its
// bucket in quantized mode, or the raw depth itself in legacy exact mode.
inline double depth_quantize(const double z, const DepthConfig& cfg) noexcept {
    if (!cfg.quantized()) return z;
    return depth_grid_boundary(depth_bucket_index(z, cfg), cfg);
}

// Three-way depth comparison under the configured rule.
// Returns +1 if `a` is closer (larger depth), -1 if farther, 0 if equal under
// the active equality rule (bit-equal doubles in exact mode, same bucket in
// quantized mode).
inline int depth_compare(const double a, const double b, const DepthConfig& cfg) noexcept {
    if (!cfg.quantized()) {
        if (a > b) return 1;
        if (a < b) return -1;
        return 0;
    }
    const std::int64_t ka = depth_bucket_index(a, cfg);
    const std::int64_t kb = depth_bucket_index(b, cfg);
    if (ka > kb) return 1;
    if (ka < kb) return -1;
    return 0;
}

// True when the two depths are considered equal by the unified rule.
inline bool depth_equal(const double a, const double b, const DepthConfig& cfg) noexcept {
    return depth_compare(a, b, cfg) == 0;
}

// Stateful depth buffer used by the rasterization call chain.
//
// In quantized mode every cell stores an integer bucket code (-1 = empty); all
// ordering/equality decisions are made on codes.  In exact mode every cell
// stores the raw double depth and the KeepFirst predicate is literally the
// legacy `!(z <= stored)` test, including its historical NaN behaviour.
class DepthBuffer {
public:
    DepthBuffer() = default;
    DepthBuffer(const int width, const int height, DepthConfig cfg) {
        init(width, height, std::move(cfg));
    }

    void init(const int width, const int height, DepthConfig cfg) {
        cfg_ = std::move(cfg);
        w_ = width;
        h_ = height;
        clear();
    }

    // (Re)allocate for a new resolution while keeping the configuration.
    void resize(const int width, const int height) {
        w_ = width;
        h_ = height;
        clear();
    }

    // Change the depth configuration and reset all cells.
    void configure(DepthConfig cfg) {
        cfg_ = std::move(cfg);
        clear();
    }

    void clear() {
        const std::size_t n = static_cast<std::size_t>(std::max(0, w_)) * static_cast<std::size_t>(std::max(0, h_));
        if (cfg_.quantized()) {
            codes_.assign(n, -1);
            depths_.clear();
        } else {
            depths_.assign(n, depth_detail::kLegacyClearDepth);
            codes_.clear();
        }
    }

    int width() const noexcept { return w_; }
    int height() const noexcept { return h_; }
    std::size_t size() const noexcept { return static_cast<std::size_t>(w_) * static_cast<std::size_t>(h_); }
    const DepthConfig& config() const noexcept { return cfg_; }

    void set_equal_policy(const DepthEqualPolicy policy) { cfg_.equal_policy = policy; }

    // Unified depth test for an incoming fragment at (x, y).  Does not mutate
    // the buffer, so the caller can still run the fragment shader and discard
    // the fragment before committing (matching the rasterizer's order).
    bool passes(const int x, const int y, const double z) const {
        const std::size_t i = index(x, y);
        if (!cfg_.quantized()) {
            const double stored = depths_[i];
            if (cfg_.equal_policy == DepthEqualPolicy::KeepLast)
                return !(z < stored); // accept closer and exactly-equal (legacy "new wins" variant)
            return !(z <= stored);    // exact legacy predicate: reject only when z <= stored
        }
        const std::int64_t incoming = depth_bucket_index(z, cfg_);
        const std::int64_t stored = codes_[i];
        if (stored < 0) return true; // empty cell: first fragment always wins
        if (incoming != stored) return incoming > stored;
        return cfg_.equal_policy == DepthEqualPolicy::KeepLast; // same bucket: explicit tie policy
    }

    // Commit a fragment that passed the test and was not discarded.
    void commit(const int x, const int y, const double z) {
        const std::size_t i = index(x, y);
        if (cfg_.quantized())
            codes_[i] = depth_bucket_index(z, cfg_);
        else
            depths_[i] = z;
    }

    // Convenience for direct buffer-level use: test then commit atomically.
    // Returns true when the fragment was accepted and the cell updated.
    bool test_and_set(const int x, const int y, const double z) {
        if (!passes(x, y, z)) return false;
        commit(x, y, z);
        return true;
    }

    // Force-write a depth without a comparison (test/seeding helpers).
    void seed(const int x, const int y, const double z) { commit(x, y, z); }

    // Canonical depth currently stored at a cell (raw depth in exact mode,
    // bucket lower boundary in quantized mode, legacy clear value when empty).
    double depth_at(const int x, const int y) const {
        const std::size_t i = index(x, y);
        if (cfg_.quantized()) {
            const std::int64_t code = codes_[i];
            return code < 0 ? depth_detail::kLegacyClearDepth : depth_grid_boundary(code, cfg_);
        }
        return depths_[i];
    }

    // Bucket code at a cell, or -1 when the cell is empty / in exact mode.
    std::int64_t bucket_at(const int x, const int y) const {
        if (!cfg_.quantized()) return -1;
        return codes_[index(x, y)];
    }

private:
    std::size_t index(const int x, const int y) const {
        assert(x >= 0 && y >= 0 && x < w_ && y < h_);
        return static_cast<std::size_t>(x) + static_cast<std::size_t>(y) * static_cast<std::size_t>(w_);
    }

    int w_ = 0;
    int h_ = 0;
    DepthConfig cfg_{};
    std::vector<double> depths_;       // exact (levels == 0) storage
    std::vector<std::int64_t> codes_;  // quantized storage; -1 = empty
};

#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC pop_options
#endif
