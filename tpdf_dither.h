#pragma once

#include <cstdint>

class TpdfDither {
public:
    // bit_depth: target output integer depth (e.g., 16 or 24)
    // seed:      deterministic PRNG seed for reproducible A/B testing
    explicit TpdfDither(int bit_depth = 24, std::uint64_t seed = 0x9E3779B97F4A7C15ULL) noexcept;

    // Quantize a single normalized f64 sample [-1.0, 1.0] to a signed 32-bit int
    // holding the target bit depth (e.g., 24-bit range [-8388608, 8388607])
    std::int32_t quantize_sample(double sample) noexcept;

    // Reset PRNG state
    void reset(std::uint64_t seed = 0x9E3779B97F4A7C15ULL) noexcept;

    int bit_depth() const noexcept;
    double scale() const noexcept;

private:
    // Fast, branchless SplitMix64 PRNG -> uniform double in [-0.5, 0.5)
    double next_uniform_centered() noexcept;

    int bit_depth_{24};
    double scale_{8388607.0};
    double min_val_{-8388608.0};
    double max_val_{8388607.0};
    std::uint64_t state_{0x9E3779B97F4A7C15ULL};
};