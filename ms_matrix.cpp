#include "ms_matrix.h"

MsMatrix::MsMatrix(double width_percent, double k_max) noexcept
    : k_max_(k_max) {
    set_width_percent(width_percent);
}

void MsMatrix::set_width_percent(double width_percent) noexcept {
    width_percent_ = std::clamp(width_percent, 0.0, 100.0);
    const double p = width_percent_ / 100.0;

    // 0% -> k = 1.0 (exact identity), 25% -> k = 1.25, 100% -> k = k_max
    side_gain_ = 1.0 + p * (k_max_ - 1.0);

    // Smooth headroom compensation: 0 dB at 0%, -0.375 dB at 25%, -1.5 dB at 100%
    const double trim_db = kMaxTrimDb * p;
    headroom_trim_ = std::pow(10.0, trim_db / 20.0);
}

double MsMatrix::width_percent() const noexcept {
    return width_percent_;
}

double MsMatrix::side_gain() const noexcept {
    return side_gain_;
}

double MsMatrix::headroom_trim() const noexcept {
    return headroom_trim_;
}

StereoFrame MsMatrix::encode(double left, double right) noexcept {
    return {
        (left + right) * kInvSqrt2,
        (left - right) * kInvSqrt2
    };
}

StereoFrame MsMatrix::decode(double mid, double side) noexcept {
    return {
        (mid + side) * kInvSqrt2,
        (mid - side) * kInvSqrt2
    };
}

void MsMatrix::process_frame(double& left, double& right) const noexcept {
    const StereoFrame ms = encode(left, right);
    const double widened_side = ms.right * side_gain_;
    const StereoFrame out = decode(ms.left, widened_side);

    left = out.left * headroom_trim_;
    right = out.right * headroom_trim_;
}

void MsMatrix::process_buffer(std::span<double> interleaved) const noexcept {
    for (std::size_t i = 0; i + 1 < interleaved.size(); i += 2) {
        process_frame(interleaved[i], interleaved[i + 1]);
    }
}