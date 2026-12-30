#include "tpdf_dither.h"

#include <algorithm>
#include <cmath>

TpdfDither::TpdfDither(int bit_depth, std::uint64_t seed) noexcept
    : bit_depth_(std::clamp(bit_depth, 8, 24)),
      state_(seed) {
    const double max_pos = static_cast<double>((1LL << (bit_depth_ - 1)) - 1);
    const double min_neg = -static_cast<double>(1LL << (bit_depth_ - 1));
    scale_ = max_pos;
    max_val_ = max_pos;
    min_val_ = min_neg;
}

double TpdfDither::next_uniform_centered() noexcept {
    // SplitMix64 step (fast, deterministic, high statistical quality)
    state_ += 0x9E3779B97F4A7C15ULL;
    std::uint64_t z = state_;
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ULL;
    z = (z ^ (z >> 27)) * 0x94D049BB133111EBULL;
    z = z ^ (z >> 31);

    // Take top 53 bits -> [0.0, 1.0), then shift to [-0.5, 0.5)
    constexpr double kInv2Pow53 = 1.0 / 9007199254740992.0; // 2^53
    return static_cast<double>(z >> 11) * kInv2Pow53 - 0.5;
}

std::int32_t TpdfDither::quantize_sample(double sample) noexcept {
    // Scale normalized [-1.0, 1.0] f64 sample into LSB units
    const double scaled = sample * scale_;

    // TPDF dither: sum of two independent uniform [-0.5, 0.5) draws -> [-1.0, 1.0) LSB
    const double dither = next_uniform_centered() + next_uniform_centered();

    // Round to nearest integer and clamp safely to target bit depth
    const double quantized = std::clamp(std::round(scaled + dither), min_val_, max_val_);
    return static_cast<std::int32_t>(quantized);
}

void TpdfDither::reset(std::uint64_t seed) noexcept {
    state_ = seed;
}

int TpdfDither::bit_depth() const noexcept {
    return bit_depth_;
}

double TpdfDither::scale() const noexcept {
    return scale_;
}