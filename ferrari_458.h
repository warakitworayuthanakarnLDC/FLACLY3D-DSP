#pragma once

#include "ms_matrix.h"
#include "sclass_cabin.h" // Reuse SeatPos

#include <array>
#include <cstddef>
#include <vector>

enum class F458Channel : int {
    Left      = 0,
    Right     = 1,
    MidCenter = 2
};

enum class F458DriverKind : int {
    Woofer  = 0,
    Mid     = 1,
    Tweeter = 2
};

struct F458SpeakerSpec {
    const char* name;
    F458Channel channel;
    F458DriverKind kind;
    double x;
    double y;
    double z;
    double min_hz;
    double max_hz;
    double trim;
};

// Ferrari 458 Spider (RHD) — 11-speaker, 640 W JBL Professional cockpit simulator:
//   - 2 clickable seats (Driver RHD + Passenger 1)
//   - 11 virtual speakers with real 3D (x, y, z) coordinates & LR4 band splits
//   - No dedicated subwoofer box (gentle roll-off below ~50 Hz)
//   - Live Top Up / Top Down toggle with ~50 ms click-free crossfade:
//       Top Up:   roof taps active, ~0.12 s cabin decay, +4.0 dB < 85 Hz cabin pressure shelf
//       Top Down: roof taps muted, non-roof taps -6 dB, ~0.03 s open-air decay, -1.5 dB < 70 Hz
//   - Optional Time Alignment toggle
//   - Zero heap allocation per audio sample, pure IEEE 754 f64.
class Ferrari458Cabin {
public:
    static constexpr std::size_t kNumSeats    = 2;
    static constexpr std::size_t kNumSpeakers = 11;
    static constexpr double kHeadRadiusMeters = 0.0875;
    static constexpr double kSpeedOfSoundMps  = 343.0;
    static constexpr double kSteeringWheelX   = 0.32;
    static constexpr double kSteeringWheelY   = 0.28;

    // Tight 2-seater cockpit interior bounds (meters)
    static constexpr double kCabinMinX = -0.68;
    static constexpr double kCabinMaxX =  0.68;
    static constexpr double kCabinMinY = -0.52;
    static constexpr double kCabinMaxY =  0.82;
    static constexpr double kRoofZ     =  0.38;

    static constexpr std::array<SeatPos, kNumSeats> kSeats = {{
        { "Driver (RHD)",       "D",   0.32, -0.08, 0.00 },
        { "Passenger 1 (Left)", "P1", -0.32, -0.08, 0.00 }
    }};

    static constexpr std::array<F458SpeakerSpec, kNumSpeakers> kSpeakers = {{
        // Front Door 6.5" Woofers (mid-bass, low elevation)
        { "Front Door Woofer L (6.5\")", F458Channel::Left,      F458DriverKind::Woofer,  -0.65,  0.32, -0.40,   45.0,   250.0, 0.90 },
        { "Front Door Woofer R (6.5\")", F458Channel::Right,     F458DriverKind::Woofer,   0.65,  0.32, -0.40,   45.0,   250.0, 0.90 },

        // Front Door & Center Dash 3" Mids
        { "Front Door Mid L (3\")",      F458Channel::Left,      F458DriverKind::Mid,     -0.65,  0.36, -0.12,  250.0,  3200.0, 0.68 },
        { "Front Door Mid R (3\")",      F458Channel::Right,     F458DriverKind::Mid,      0.65,  0.36, -0.12,  250.0,  3200.0, 0.68 },
        { "Center Dash Mid (3\")",       F458Channel::MidCenter, F458DriverKind::Mid,      0.00,  0.68, -0.04,  250.0,  3200.0, 0.48 },

        // Dash / A-Pillar Tweeters
        { "Dash / A-Pillar Tweeter L",   F458Channel::Left,      F458DriverKind::Tweeter, -0.60,  0.56,  0.03, 3200.0, 20000.0, 0.68 },
        { "Dash / A-Pillar Tweeter R",   F458Channel::Right,     F458DriverKind::Tweeter,  0.60,  0.56,  0.03, 3200.0, 20000.0, 0.68 },

        // Rear Firewall 3" Mids & Tweeters
        { "Rear Firewall Mid L (3\")",   F458Channel::Left,      F458DriverKind::Mid,     -0.42, -0.46, -0.05,  180.0,  3200.0, 0.42 },
        { "Rear Firewall Mid R (3\")",   F458Channel::Right,     F458DriverKind::Mid,      0.42, -0.46, -0.05,  180.0,  3200.0, 0.42 },
        { "Rear Firewall Tweeter L",     F458Channel::Left,      F458DriverKind::Tweeter, -0.44, -0.46,  0.04, 3200.0, 20000.0, 0.36 },
        { "Rear Firewall Tweeter R",     F458Channel::Right,     F458DriverKind::Tweeter,  0.44, -0.46,  0.04, 3200.0, 20000.0, 0.36 }
    }};

    explicit Ferrari458Cabin(double sample_rate = 44100.0);

    // Update active seat [0..1], Time Alignment toggle, and Top Up / Top Down roof state
    void set_config(int seat_index, bool time_align, bool top_down) noexcept;

    // Process one stereo frame -> returns 11-speaker 458 Spider binaural output in f64
    StereoFrame process_frame(double left, double right) noexcept;

    void reset() noexcept;

private:
    struct Biquad {
        double b0{1.0}, b1{0.0}, b2{0.0}, a1{0.0}, a2{0.0};
        double z1{0.0}, z2{0.0};

        void set_lowpass(double sr, double fc, double q = 0.7071067811865475) noexcept;
        void set_highpass(double sr, double fc, double q = 0.7071067811865475) noexcept;
        void set_lowshelf(double sr, double fc, double gain_db, double q = 0.7071067811865475) noexcept;
        double process(double x) noexcept;
        void reset() noexcept { z1 = 0.0; z2 = 0.0; }
    };

    struct LR4 {
        Biquad lp1, lp2, hp1, hp2;
        void configure(double sr, double fc) noexcept;
        void split(double x, double& low, double& high) noexcept;
        void reset() noexcept { lp1.reset(); lp2.reset(); hp1.reset(); hp2.reset(); }
    };

    struct SpeakerRuntime {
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

    struct CockpitTap {
        std::size_t delay_samples{1};
        double base_gain{0.0};
        double pan_l{0.7071};
        double pan_r{0.7071};
        double lp_alpha{0.5};
        double lp_state{0.0};
        bool is_roof{false};
    };

    struct CockpitFdnLine {
        std::vector<double> buf;
        std::size_t pos{0};
        double fb_top_up{0.5};
        double fb_top_down{0.1};
        double damp_alpha{0.5};
        double damp_state{0.0};
    };

    double lp_alpha(double cutoff_hz) const noexcept;
    void recompute_targets() noexcept;
    void init_reflections();
    static double read_hermite(const std::vector<double>& buf, std::size_t write_pos, double delay) noexcept;
    StereoFrame process_speaker(double input, SpeakerRuntime& rt) noexcept;
    StereoFrame process_reflections(double mono_in, double diff_in, double top_mix) noexcept;

    double sample_rate_{44100.0};
    double smooth_coeff_{0.002};
    double base_delay_{20.0};
    double elev_lp_alpha_{0.4};

    int seat_index_{-1};
    bool time_align_{true};
    bool top_down_{false};
    bool targets_ready_{false};

    double top_mix_{0.0};      // 0.0 = Top Up, 1.0 = Top Down
    double top_mix_step_{0.001};

    // Shared LR4 / Butterworth crossover bands
    Biquad woof_hp_l_45_, woof_hp_r_45_;
    LR4 xo_l_250_, xo_r_250_, xo_m_250_;
    LR4 xo_l_3k2_, xo_r_3k2_, xo_m_3k2_;
    Biquad rear_hp_l_180_, rear_hp_r_180_;
    Biquad rear_lp_l_3k2_, rear_lp_r_3k2_;

    // Parallel Top-Up (+4 dB < 85 Hz) and Top-Down (-1.5 dB < 70 Hz) cabin pressure shelves
    Biquad shelf_up_l_, shelf_up_r_;
    Biquad shelf_dn_l_, shelf_dn_r_;

    std::array<SpeakerRuntime, kNumSpeakers> speakers_{};

    static constexpr std::size_t kNumTaps     = 6; // 3 glass/door/firewall + 3 roof
    static constexpr std::size_t kNumFdnLines = 4;
    std::vector<double> er_buf_;
    std::size_t er_pos_{0};
    std::array<CockpitTap, kNumTaps> er_taps_{};
    std::array<CockpitFdnLine, kNumFdnLines> fdn_{};
};
