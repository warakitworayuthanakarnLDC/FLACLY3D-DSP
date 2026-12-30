#include "fir_crossover.h"

#include <algorithm>
#include <cmath>
#include <numbers>

FirCrossover::FirCrossover(double sample_rate, double cutoff_hz, std::size_t num_taps)
    : num_taps_((num_taps % 2 == 0) ? num_taps + 1 : num_taps),
      delay_samples_((num_taps_ - 1) / 2),
      coeffs_(num_taps_, 0.0),
      delay_line_(num_taps_, 0.0) {
    design_blackman_harris_sinc(sample_rate, cutoff_hz);
}

void FirCrossover::design_blackman_harris_sinc(double sample_rate, double cutoff_hz) {
    const double fc = cutoff_hz / sample_rate; // Normalized cutoff [0, 0.5]
    const double mid = static_cast<double>(delay_samples_);
    const double N_minus_1 = static_cast<double>(num_taps_ - 1);

    // 4-term Blackman-Harris window coefficients (~ -92 dB stopband sidelobes)
    constexpr double a0 = 0.35875;
    constexpr double a1 = 0.48829;
    constexpr double a2 = 0.14128;
    constexpr double a3 = 0.01168;
    constexpr double two_pi = 2.0 * std::numbers::pi;

    double sum = 0.0;
    for (std::size_t n = 0; n < num_taps_; ++n) {
        const double x = static_cast<double>(n) - mid;

        // Ideal sinc low-pass response
        double sinc = 0.0;
        if (std::abs(x) < 1e-12) {
            sinc = 2.0 * fc;
        } else {
            sinc = std::sin(two_pi * fc * x) / (std::numbers::pi * x);
        }

        // Blackman-Harris window
        const double w = a0
                       - a1 * std::cos(two_pi * static_cast<double>(n) / N_minus_1)
                       + a2 * std::cos(2.0 * two_pi * static_cast<double>(n) / N_minus_1)
                       - a3 * std::cos(3.0 * two_pi * static_cast<double>(n) / N_minus_1);

        coeffs_[n] = sinc * w;
        sum += coeffs_[n];
    }

    // Normalize so DC gain = exactly 1.0 in f64
    for (double& c : coeffs_) {
        c /= sum;
    }
}

CrossoverBands FirCrossover::process_sample(double input) noexcept {
    // 1. Write newest sample into the circular delay line
    delay_line_[write_idx_] = input;

    // 2. Direct-form FIR convolution (f64)
    double low = 0.0;
    std::size_t read_idx = write_idx_;
    for (std::size_t k = 0; k < num_taps_; ++k) {
        low += coeffs_[k] * delay_line_[read_idx];
        if (read_idx == 0) {
            read_idx = num_taps_ - 1;
        } else {
            --read_idx;
        }
    }

    // 3. Grab the exact time-aligned center sample for perfect reconstruction
    const std::size_t delayed_idx = (write_idx_ + num_taps_ - delay_samples_) % num_taps_;
    const double delayed_input = delay_line_[delayed_idx];

    // 4. Advance circular buffer pointer
    write_idx_ = (write_idx_ + 1) % num_taps_;

    // 5. Complementary high band: low + high == delayed_input
    return { low, delayed_input - low };
}

std::size_t FirCrossover::group_delay() const noexcept {
    return delay_samples_;
}

void FirCrossover::reset() noexcept {
    std::fill(delay_line_.begin(), delay_line_.end(), 0.0);
    write_idx_ = 0;
}