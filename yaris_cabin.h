#pragma once

#include "ms_matrix.h"
#include "sclass_cabin.h" // Reuse SeatPos definition

#include <array>
#include <cstddef>
#include <vector>

struct YarisSpeakerSpec {
    const char* name;
    bool is_right;
    double x;
    double y;
    double z;
    double min_hz;
    double max_hz;
    double trim;
};

// 2008 Toyota Yaris (RHD, 4-speaker basic hatchback) cabin simulator:
//   - 1.39 m x 1.96 m compact interior, 5 clickable seats (Driver RHD + 4 passengers)
//   - 4 full-band drivers (NO crossover split), Time Alignment OFF by default
//   - Optional Sedan Rear Deck variant (6x9" rear speakers at +/-0.48, -0.92, -0.05)
//   - Very short 2-8 ms early reflections + ~0.13 s tight hatchback decay
//   - Zero heap allocation per audio sample, pure IEEE 754 f64.
class YarisCabin {
public:
    static constexpr std::size_t kNumSeats    = 5;
    static constexpr std::size_t kNumSpeakers = 4;
    static constexpr double kHeadRadiusMeters = 0.0875;
    static constexpr double kSpeedOfSoundMps  = 343.0;
    static constexpr double kSteeringWheelX   = 0.34;
    static constexpr double kSteeringWheelY   = 0.45;

    static constexpr double kCabinMinX = -0.695;
    static constexpr double kCabinMaxX =  0.695;
    static constexpr double kCabinMinY = -0.98;
    static constexpr double kCabinMaxY =  0.98;

    static constexpr std::array<SeatPos, kNumSeats> kSeats = {{
        { "Driver (RHD)",              "D",   0.34,  0.15, 0.00 },
        { "Passenger 1 (Front Left)",  "P1", -0.34,  0.15, 0.00 },
        { "Passenger 2 (Rear Left)",   "P2", -0.35, -0.60, 0.00 },
        { "Passenger 3 (Rear Center)", "P3",  0.00, -0.60, 0.00 },
        { "Passenger 4 (Rear Right)",  "P4",  0.35, -0.60, 0.00 }
    }};

    static constexpr std::array<YarisSpeakerSpec, kNumSpeakers> kHatchSpeakers = {{
        { "Front Door 6.5\" L", false, -0.67,  0.48, -0.45, 60.0, 18000.0, 0.85 },
        { "Front Door 6.5\" R", true,   0.67,  0.48, -0.45, 60.0, 18000.0, 0.85 },
        { "Rear Door 5.25\" L", false, -0.67, -0.42, -0.42, 75.0, 17000.0, 0.72 },
        { "Rear Door 5.25\" R", true,   0.67, -0.42, -0.42, 75.0, 17000.0, 0.72 }
    }};

    static constexpr std::array<YarisSpeakerSpec, kNumSpeakers> kSedanDeckSpeakers = {{
        { "Front Door 6.5\" L",  false, -0.67,  0.48, -0.45, 60.0, 18000.0, 0.85 },
        { "Front Door 6.5\" R",  true,   0.67,  0.48, -0.45, 60.0, 18000.0, 0.85 },
        { "Rear Deck 6x9\" L",   false, -0.48, -0.92, -0.05, 55.0, 18000.0, 0.82 },
        { "Rear Deck 6x9\" R",   true,   0.48, -0.92, -0.05, 55.0, 18000.0, 0.82 }
    }};

    explicit YarisCabin(double sample_rate = 44100.0);

    // Update active seat [0..4], optional Time Alignment (default false), and Rear Deck 6x9" variant
    void set_config(int seat_index, bool time_align, bool rear_deck) noexcept;

    // Process one stereo frame -> returns full-range 4-speaker cabin binaural output in f64
    StereoFrame process_frame(double left, double right) noexcept;

    void reset() noexcept;

    static const std::array<YarisSpeakerSpec, kNumSpeakers>& speakers_for(bool rear_deck) noexcept {
        return rear_deck ? kSedanDeckSpeakers : kHatchSpeakers;
    }

private:
    struct Biquad {
        double b0{1.0}, b1{0.0}, b2{0.0}, a1{0.0}, a2{0.0};
        double z1{0.0}, z2{0.0};

        void set_lowpass(double sr, double fc, double q = 0.7071067811865475) noexcept;
        void set_highpass(double sr, double fc, double q = 0.7071067811865475) noexcept;
        double process(double x) noexcept;
        void reset() noexcept { z1 = 0.0; z2 = 0.0; }
    };

    struct SpeakerRuntime {
        Biquad hp_band;
        Biquad lp_band;

        double tgt_delay_l{8.0}, tgt_delay_r{8.0};
        double tgt_gain_l{0.5},  tgt_gain_r{0.5};
        double tgt_shadow_l{1.0}, tgt_shadow_r{1.0};
        double tgt_rear_alpha{1.0};
        double tgt_elev_tilt{0.0};

        double delay_l{8.0}, delay_r{8.0};
        double gain_l{0.5},  gain_r{0.5};
        double shadow_l{1.0}, shadow_r{1.0};
        double rear_alpha{1.0};
        double elev_tilt{0.0};

        double lp_rear{0.0};
        double lp_elev{0.0};
        double lp_shadow_l{0.0};
        double lp_shadow_r{0.0};

        std::vector<double> delay_buf;
        std::size_t write_pos{0};
    };

    struct HatchTap {
        std::size_t delay_samples{1};
        double gain{0.0};
        double pan_l{0.7071};
        double pan_r{0.7071};
        double lp_alpha{0.5};
        double lp_state{0.0};
    };

    struct HatchFdnLine {
        std::vector<double> buf;
        std::size_t pos{0};
        double feedback{0.3};
        double damp_alpha{0.5};
        double damp_state{0.0};
    };

    double lp_alpha(double cutoff_hz) const noexcept;
    void recompute_targets() noexcept;
    void init_reflections();
    static double read_hermite(const std::vector<double>& buf, std::size_t write_pos, double delay) noexcept;
    StereoFrame process_speaker(double input, SpeakerRuntime& rt) noexcept;
    StereoFrame process_reflections(double mono_in, double diff_in) noexcept;

    double sample_rate_{44100.0};
    double smooth_coeff_{0.002};
    double base_delay_{20.0};
    double elev_lp_alpha_{0.4};

    int seat_index_{-1};
    bool time_align_{false};
    bool rear_deck_{false};
    bool targets_ready_{false};

    std::array<SpeakerRuntime, kNumSpeakers> speakers_{};

    static constexpr std::size_t kNumTaps     = 6;
    static constexpr std::size_t kNumFdnLines = 4;
    std::vector<double> er_buf_;
    std::size_t er_pos_{0};
    std::array<HatchTap, kNumTaps> er_taps_{};
    std::array<HatchFdnLine, kNumFdnLines> fdn_{};
};
