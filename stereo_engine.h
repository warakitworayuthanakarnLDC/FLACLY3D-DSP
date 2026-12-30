#pragma once

#include "fir_crossover.h"
#include "ms_matrix.h"
#include "tpdf_dither.h"

#include <cstddef>
#include <cstdint>
#include <vector>

struct IntStereoFrame {
    std::int32_t left;
    std::int32_t right;
};

class StereoEngine {
public:
    StereoEngine(double sample_rate = 44100.0,
                 double width_percent = 25.0,
                 double cutoff_hz = 120.0,
                 std::size_t fir_taps = 511,
                 int output_bit_depth = 24,
                 double k_max = 2.0);

    // Update the 0-100% slider live
    void set_width_percent(double width_percent) noexcept;
    double width_percent() const noexcept;

    // Process one normalized f64 stereo frame -> returns f64 frame
    StereoFrame process_frame_f64(double left, double right) noexcept;

    // Process one normalized f64 stereo frame -> returns TPDF-dithered integer frame
    IntStereoFrame process_frame_int(double left, double right) noexcept;

    std::size_t latency_samples() const noexcept;
    void reset() noexcept;

private:
    MsMatrix matrix_;
    FirCrossover side_crossover_;
    TpdfDither dither_l_;
    TpdfDither dither_r_;

    // Circular delay line to keep Mid (M) time-aligned with Side (S)
    std::vector<double> mid_delay_line_;
    std::size_t mid_write_idx_{0};
};