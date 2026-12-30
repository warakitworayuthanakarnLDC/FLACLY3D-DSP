#include "stereo_engine.h"

#include <cmath>
#include <iomanip>
#include <iostream>
#include <vector>

int main() {
    constexpr double sample_rate = 44100.0;
    constexpr std::size_t num_frames = 1000;
    constexpr double two_pi = 6.28318530717958647692;

    // Generate test stereo signal (50 Hz mono bass + 4 kHz stereo high)
    std::vector<StereoFrame> input(num_frames);
    for (std::size_t n = 0; n < num_frames; ++n) {
        const double t = static_cast<double>(n) / sample_rate;
        const double bass = 0.4 * std::sin(two_pi * 50.0 * t);
        const double high = 0.4 * std::sin(two_pi * 4000.0 * t);
        input[n] = { bass + high, bass - high };
    }

    // 1. End-to-end 0% bypass precision check
    StereoEngine bypass(sample_rate, 0.0, 120.0, 511, 24);
    const std::size_t delay = bypass.latency_samples();
    double max_err = 0.0;

    for (std::size_t n = 0; n < num_frames; ++n) {
        const StereoFrame out = bypass.process_frame_f64(input[n].left, input[n].right);
        if (n >= delay) {
            const StereoFrame& exp = input[n - delay];
            max_err = std::max(max_err, std::abs(out.left - exp.left));
            max_err = std::max(max_err, std::abs(out.right - exp.right));
        }
    }

    std::cout << std::scientific << std::setprecision(16);
    std::cout << "[0% Full Engine] Latency: " << delay << " samples\n";
    std::cout << "[0% Full Engine] Max f64 round-trip error: " << max_err << "\n\n";

    // 2. 25% widening + 24-bit TPDF dither output check
    StereoEngine enhancer(sample_rate, 25.0, 120.0, 511, 24);
    IntStereoFrame last{};
    for (std::size_t n = 0; n < num_frames; ++n) {
        last = enhancer.process_frame_int(input[n].left, input[n].right);
    }

    std::cout << "[25% + 24-bit TPDF Dither] Sample " << (num_frames - 1)
              << ": L=" << last.left << ", R=" << last.right << "\n";
    return 0;
}