#include "stereo_engine.h"

#include <algorithm>

StereoEngine::StereoEngine(double sample_rate,
                           double width_percent,
                           double cutoff_hz,
                           std::size_t fir_taps,
                           int output_bit_depth,
                           double k_max)
    : matrix_(width_percent, k_max),
      side_crossover_(sample_rate, cutoff_hz, fir_taps),
      dither_l_(output_bit_depth, 0x9E3779B97F4A7C15ULL),
      dither_r_(output_bit_depth, 0xD1B54A32D192ED03ULL), // Independent seed for R
      mid_delay_line_(side_crossover_.group_delay(), 0.0) {}

void StereoEngine::set_width_percent(double width_percent) noexcept {
    matrix_.set_width_percent(width_percent);
}

double StereoEngine::width_percent() const noexcept {
    return matrix_.width_percent();
}

StereoFrame StereoEngine::process_frame_f64(double left, double right) noexcept {
    // 1. Orthonormal M/S Encode
    const StereoFrame ms = MsMatrix::encode(left, right);
    const double mid = ms.left;
    const double side = ms.right;

    // 2. Time-align Mid (M) using the exact FIR group delay
    const double delayed_mid = mid_delay_line_[mid_write_idx_];
    mid_delay_line_[mid_write_idx_] = mid;
    mid_write_idx_ = (mid_write_idx_ + 1) % mid_delay_line_.size();

    // 3. Linear-phase split on Side (S): < 120 Hz untouched, > 120 Hz widened
    const CrossoverBands side_bands = side_crossover_.process_sample(side);
    const double processed_side = side_bands.low + (side_bands.high * matrix_.side_gain());

    // 4. Orthonormal M/S Decode + headroom trim
    const StereoFrame decoded = MsMatrix::decode(delayed_mid, processed_side);
    const double trim = matrix_.headroom_trim();

    return { decoded.left * trim, decoded.right * trim };
}

IntStereoFrame StereoEngine::process_frame_int(double left, double right) noexcept {
    const StereoFrame out = process_frame_f64(left, right);
    return {
        dither_l_.quantize_sample(out.left),
        dither_r_.quantize_sample(out.right)
    };
}

std::size_t StereoEngine::latency_samples() const noexcept {
    return side_crossover_.group_delay();
}

void StereoEngine::reset() noexcept {
    side_crossover_.reset();
    std::fill(mid_delay_line_.begin(), mid_delay_line_.end(), 0.0);
    mid_write_idx_ = 0;
    dither_l_.reset(0x9E3779B97F4A7C15ULL);
    dither_r_.reset(0xD1B54A32D192ED03ULL);
}