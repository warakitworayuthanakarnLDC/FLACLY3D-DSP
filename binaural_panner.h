#pragma once

#include "ms_matrix.h"

#include <cstddef>
#include <vector>

struct SpatialParams {
    double listener_x{0.0};
    double listener_y{0.0};
    double source_x{0.0};
    double source_y{2.0};
    double ref_distance{1.0};
    double speaker_spread_deg{35.0};
};

// Zero-allocation-per-sample IEEE 754 f64 2D binaural panner for stereo input.
// Places virtual Left/Right speakers at +/- speaker_spread_deg around the source
// anchor relative to the listener (facing +y) and renders:
//   - Woodworth spherical-head ITD via 4-point Hermite fractional delay
//   - Equal-power ILD + far-ear 1-pole head-shadow low-pass
//   - Inverse-distance attenuation clamped at ref_distance
//   - Air absorption & subtle rear pinna warmth low-pass filters
class BinauralPanner {
public:
    static constexpr double kHeadRadiusMeters = 0.0875;
    static constexpr double kSpeedOfSoundMps  = 343.0;
    static constexpr double kMaxItdSec        = (kHeadRadiusMeters / kSpeedOfSoundMps) * 2.5707963267948966; // (1 + pi/2)

    explicit BinauralPanner(double sample_rate = 44100.0);

    // Update target 2D geometry (call once per block or per frame; smoothed internally)
    void set_params(const SpatialParams& params) noexcept;

    // Process one stereo frame -> returns binaural (L, R) frame in f64
    StereoFrame process_frame(double left, double right) noexcept;

    // Reset all delay lines, filter states, and snap smoothers to current targets
    void reset() noexcept;

    double sample_rate() const noexcept { return sample_rate_; }
    std::size_t base_delay_samples() const noexcept { return base_delay_samples_; }

    // Pure geometry helpers (shared with UI readouts)
    static double compute_distance(double lis_x, double lis_y, double src_x, double src_y) noexcept;
    static double compute_azimuth_rad(double lis_x, double lis_y, double src_x, double src_y) noexcept;
    static double fold_front_back_rad(double azimuth_rad) noexcept;
    static double compute_itd_sec(double azimuth_rad) noexcept;

private:
    struct SpeakerTarget {
        double delay_l{0.0};
        double delay_r{0.0};
        double gain_l{0.7071067811865475};
        double gain_r{0.7071067811865475};
        double dist_gain{1.0};
        double alpha_pre{1.0};
        double alpha_l{1.0};
        double alpha_r{1.0};
    };

    struct SpeakerState {
        // Smoothed parameters
        double delay_l{0.0};
        double delay_r{0.0};
        double gain_l{0.7071067811865475};
        double gain_r{0.7071067811865475};
        double dist_gain{1.0};
        double alpha_pre{1.0};
        double alpha_l{1.0};
        double alpha_r{1.0};

        // 1-pole LP states
        double lp_pre{0.0};
        double lp_l{0.0};
        double lp_r{0.0};

        // Pre-allocated fractional delay line
        std::vector<double> delay_buf;
        std::size_t write_pos{0};
    };

    SpeakerTarget compute_speaker_target(double azimuth_rad, double distance_m, double ref_dist_m) const noexcept;
    double lp_alpha(double cutoff_hz) const noexcept;
    static double read_hermite(const std::vector<double>& buf, std::size_t write_pos, double delay) noexcept;
    StereoFrame process_speaker(double input, SpeakerState& st, const SpeakerTarget& tgt) noexcept;

    double sample_rate_{44100.0};
    double smooth_coeff_{0.002};
    double base_delay_{36.0};
    std::size_t base_delay_samples_{36};

    SpeakerTarget tgt_l_{};
    SpeakerTarget tgt_r_{};
    SpeakerState st_l_{};
    SpeakerState st_r_{};
    bool initialized_{false};
};
