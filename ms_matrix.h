#pragma once

#include <algorithm>
#include <cmath>
#include <numbers>
#include <span>

struct StereoFrame {
    double left;
    double right;
};

class MsMatrix {
public:
    // Slider range: 0.0 (bypass / identity) to 100.0 (max width)
    // k_max: Side gain ceiling at 100% (default 2.0 = +6.02 dB Side boost)
    explicit MsMatrix(double width_percent = 25.0, double k_max = 2.0) noexcept;

    // Update the 0-100% slider safely (clamped to [0.0, 100.0])
    void set_width_percent(double width_percent) noexcept;
    double width_percent() const noexcept;
    double side_gain() const noexcept;
    double headroom_trim() const noexcept;

    // Encode a single (L, R) pair into orthonormal (M, S) in f64
    static StereoFrame encode(double left, double right) noexcept;

    // Decode a single (M, S) pair back to (L, R) in f64
    static StereoFrame decode(double mid, double side) noexcept;

    // Process a single stereo frame in-place (encode -> width -> trim -> decode)
    void process_frame(double& left, double& right) const noexcept;

    // Process an interleaved stereo buffer [L0, R0, L1, R1, ...] with zero copies
    void process_buffer(std::span<double> interleaved) const noexcept;

private:
    static constexpr double kInvSqrt2 = std::numbers::sqrt2 / 2.0; // 1 / sqrt(2) in f64
    static constexpr double kMaxTrimDb = -1.5;

    double width_percent_{0.0};
    double k_max_{2.0};
    double side_gain_{1.0};
    double headroom_trim_{1.0};
};