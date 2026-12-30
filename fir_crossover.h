#pragma once

#include <cstddef>
#include <vector>

struct CrossoverBands {
    double low;   // < cutoff_hz (untouched / phase-coherent bass)
    double high;  // > cutoff_hz (widened high band)
};

class FirCrossover {
public:
    // sample_rate: e.g., 44100.0, 48000.0, 96000.0
    // cutoff_hz:   crossover frequency (default 120.0 Hz)
    // num_taps:    MUST be odd for exact integer group delay (default 511 taps)
    FirCrossover(double sample_rate = 44100.0,
                 double cutoff_hz = 120.0,
                 std::size_t num_taps = 511);

    // Process a single sample -> returns {low, high} bands
    CrossoverBands process_sample(double input) noexcept;

    // Exact integer delay in samples to keep Mid (M) time-aligned with Side (S)
    std::size_t group_delay() const noexcept;

    // Reset internal circular delay line to zero
    void reset() noexcept;

private:
    void design_blackman_harris_sinc(double sample_rate, double cutoff_hz);

    std::size_t num_taps_{511};
    std::size_t delay_samples_{255};
    std::vector<double> coeffs_;       // Normalized linear-phase LP kernel (f64)
    std::vector<double> delay_line_;   // Pre-allocated circular buffer (f64)
    std::size_t write_idx_{0};
};