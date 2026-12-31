#pragma once

#include "ms_matrix.h"

#include <array>
#include <cstddef>
#include <vector>

struct SeatPos {
    const char* name;
    const char* short_label;
    double x;
    double y;
    double z;
};

enum class DriverChannel : int {
    Left      = 0,
    Right     = 1,
    MidCenter = 2,
    AmbientL  = 3,
    AmbientR  = 4
};

enum class CabinDriverKind : int {
    Sub      = 0,
    Woofer   = 1,
    Mid      = 2,
    Tweeter  = 3,
    Overhead = 4,
    Headrest = 5
};

struct SpeakerSpec {
    const char* name;
    DriverChannel channel;
    CabinDriverKind kind;
    double x;
    double y;
    double z;
    double min_hz;
    double max_hz;
    double trim; // Per-driver acoustic balance trim
};

// W223 S-Class (RHD) cabin simulator:
//   - 5 selectable seat positions (Driver RHD + 4 passengers)
//   - 25 virtual speakers with real 3D (x, y, z) coordinates & LR4 band splits
//   - Optional Time Alignment (Seat Focus) toggle
//   - Woodworth ITD (4-point Hermite fractional delay), ILD + head shadow,
//     subtle elevation shelf filter driven by sin(phi), and short glass/dash
//     cabin early reflections (~0.15 s decay tail)
//   - Zero heap allocation per audio sample, pure IEEE 754 f64.
class SClassCabin {
public:
    static constexpr std::size_t kNumSeats    = 5;
    static constexpr std::size_t kNumSpeakers = 25;
    static constexpr double kHeadRadiusMeters = 0.0875;
    static constexpr double kSpeedOfSoundMps  = 343.0;
    static constexpr double kSteeringWheelX   = 0.38;
    static constexpr double kSteeringWheelY   = 0.48;

    // Cabin interior world bounds (meters)
    static constexpr double kCabinMinX = -0.79;
    static constexpr double kCabinMaxX =  0.79;
    static constexpr double kCabinMinY = -1.10;
    static constexpr double kCabinMaxY =  1.00;

    static constexpr std::array<SeatPos, kNumSeats> kSeats = {{
        { "Driver (RHD)",              "D",   0.38,  0.18, 0.00 },
        { "Passenger 1 (Front Left)",  "P1", -0.38,  0.18, 0.00 },
        { "Passenger 2 (Rear Left)",   "P2", -0.42, -0.68, 0.00 },
        { "Passenger 3 (Rear Center)", "P3",  0.00, -0.68, 0.00 },
        { "Passenger 4 (Rear Right)",  "P4",  0.42, -0.68, 0.00 }
    }};

    static constexpr std::array<SpeakerSpec, kNumSpeakers> kSpeakers = {{
        // Sub & Bass (low elevation)
        { "Trunk / Parcel Shelf Sub", DriverChannel::MidCenter, CabinDriverKind::Sub,       0.00, -1.05, -0.35,    20.0,    80.0, 0.72 },
        { "Frontbass Woofer L",       DriverChannel::Left,      CabinDriverKind::Woofer,   -0.62,  0.78, -0.55,    40.0,   200.0, 0.70 },
        { "Frontbass Woofer R",       DriverChannel::Right,     CabinDriverKind::Woofer,    0.62,  0.78, -0.55,    40.0,   200.0, 0.70 },

        // Midrange (door & dash elevation)
        { "Center Dash Mid",          DriverChannel::MidCenter, CabinDriverKind::Mid,       0.00,  0.85, -0.08,   200.0,  3000.0, 0.42 },
        { "Front Door Mid L",         DriverChannel::Left,      CabinDriverKind::Mid,      -0.76,  0.50, -0.12,   200.0,  3000.0, 0.56 },
        { "Front Door Mid R",         DriverChannel::Right,     CabinDriverKind::Mid,       0.76,  0.50, -0.12,   200.0,  3000.0, 0.56 },
        { "Rear Door Mid L",          DriverChannel::Left,      CabinDriverKind::Mid,      -0.76, -0.45, -0.12,   200.0,  3000.0, 0.36 },
        { "Rear Door Mid R",          DriverChannel::Right,     CabinDriverKind::Mid,       0.76, -0.45, -0.12,   200.0,  3000.0, 0.36 },
        { "Rear Parcel Mid L",        DriverChannel::Left,      CabinDriverKind::Mid,      -0.52, -1.00, -0.05,   200.0,  3000.0, 0.30 },
        { "Rear Parcel Mid R",        DriverChannel::Right,     CabinDriverKind::Mid,       0.52, -1.00, -0.05,   200.0,  3000.0, 0.30 },

        // Tweeters (ear/eye level)
        { "Center Dash Tweeter",      DriverChannel::MidCenter, CabinDriverKind::Tweeter,   0.00,  0.86,  0.00,  3000.0, 20000.0, 0.42 },
        { "A-Pillar 3D Tweeter L",    DriverChannel::Left,      CabinDriverKind::Tweeter,  -0.72,  0.68,  0.05,  3000.0, 20000.0, 0.58 },
        { "A-Pillar 3D Tweeter R",    DriverChannel::Right,     CabinDriverKind::Tweeter,   0.72,  0.68,  0.05,  3000.0, 20000.0, 0.58 },
        { "Rear Door Tweeter L",      DriverChannel::Left,      CabinDriverKind::Tweeter,  -0.74, -0.35,  0.04,  3000.0, 20000.0, 0.34 },
        { "Rear Door Tweeter R",      DriverChannel::Right,     CabinDriverKind::Tweeter,   0.74, -0.35,  0.04,  3000.0, 20000.0, 0.34 },
        { "Rear Parcel Tweeter L",    DriverChannel::Left,      CabinDriverKind::Tweeter,  -0.58, -1.00,  0.02,  3000.0, 20000.0, 0.28 },
        { "Rear Parcel Tweeter R",    DriverChannel::Right,     CabinDriverKind::Tweeter,   0.58, -1.00,  0.02,  3000.0, 20000.0, 0.28 },

        // 3D Overhead (ambient early-reflection feed to prevent vertical comb filtering)
        { "Overhead Front L",         DriverChannel::AmbientL,  CabinDriverKind::Overhead, -0.30,  0.32,  0.48,   300.0, 20000.0, 0.32 },
        { "Overhead Front R",         DriverChannel::AmbientR,  CabinDriverKind::Overhead,  0.30,  0.32,  0.48,   300.0, 20000.0, 0.32 },
        { "Overhead Rear L",          DriverChannel::AmbientL,  CabinDriverKind::Overhead, -0.35, -0.52,  0.48,   300.0, 20000.0, 0.28 },
        { "Overhead Rear R",          DriverChannel::AmbientR,  CabinDriverKind::Overhead,  0.35, -0.52,  0.48,   300.0, 20000.0, 0.28 },

        // Near-Ear Headrest
        { "Headrest Driver L",        DriverChannel::Left,      CabinDriverKind::Headrest,  0.26,  0.08,  0.05,   250.0, 20000.0, 0.22 },
        { "Headrest Driver R",        DriverChannel::Right,     CabinDriverKind::Headrest,  0.50,  0.08,  0.05,   250.0, 20000.0, 0.22 },
        { "Headrest Pass1 L",         DriverChannel::Left,      CabinDriverKind::Headrest, -0.50,  0.08,  0.05,   250.0, 20000.0, 0.22 },
        { "Headrest Pass1 R",         DriverChannel::Right,     CabinDriverKind::Headrest, -0.26,  0.08,  0.05,   250.0, 20000.0, 0.22 }
    }};

    explicit SClassCabin(double sample_rate = 44100.0);

    // Select active seat [0..4] and Time Alignment toggle (call once per block)
    void set_config(int seat_index, bool time_align) noexcept;

    // Process one stereo frame -> returns 3D cabin binaural frame in f64
    StereoFrame process_frame(double left, double right) noexcept;

    // Reset all filters, delay lines, reflections, and snap smoothers
    void reset() noexcept;

    int seat_index() const noexcept { return seat_index_; }
    bool time_align() const noexcept { return time_align_; }
    double sample_rate() const noexcept { return sample_rate_; }

private:
    struct Biquad {
        double b0{1.0}, b1{0.0}, b2{0.0}, a1{0.0}, a2{0.0};
        double z1{0.0}, z2{0.0};

        void set_lowpass(double sr, double fc, double q = 0.7071067811865475) noexcept;
        void set_highpass(double sr, double fc, double q = 0.7071067811865475) noexcept;
        double process(double x) noexcept;
        void reset() noexcept { z1 = 0.0; z2 = 0.0; }
    };

    // 4th-order Linkwitz-Riley (cascaded Butterworth 2nd-order)
    struct LR4 {
        Biquad lp1, lp2, hp1, hp2;
        void configure(double sr, double fc) noexcept;
        void split(double x, double& low, double& high) noexcept;
        void reset() noexcept { lp1.reset(); lp2.reset(); hp1.reset(); hp2.reset(); }
    };

    struct SpeakerRuntime {
        // Target parameters (updated on seat / time-align change)
        double tgt_delay_l{8.0};
        double tgt_delay_r{8.0};
        double tgt_gain_l{0.5};
        double tgt_gain_r{0.5};
        double tgt_shadow_l{1.0};
        double tgt_shadow_r{1.0};
        double tgt_rear_alpha{1.0};
        double tgt_elev_tilt{0.0};

        // Smoothed parameters
        double delay_l{8.0};
        double delay_r{8.0};
        double gain_l{0.5};
        double gain_r{0.5};
        double shadow_l{1.0};
        double shadow_r{1.0};
        double rear_alpha{1.0};
        double elev_tilt{0.0};

        // Filter states
        double lp_rear{0.0};
        double lp_elev{0.0};
        double lp_shadow_l{0.0};
        double lp_shadow_r{0.0};

        // Pre-allocated fractional delay line
        std::vector<double> delay_buf;
        std::size_t write_pos{0};
    };

    struct CabinTap {
        std::size_t delay_samples{1};
        double gain{0.0};
        double pan_l{0.7071};
        double pan_r{0.7071};
        double lp_alpha{0.5};
        double lp_state{0.0};
    };

    struct CabinFdnLine {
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
    StereoFrame process_cabin_reflections(double mono_in, double diff_in) noexcept;

    double sample_rate_{44100.0};
    double smooth_coeff_{0.002};
    double base_delay_{20.0};
    double elev_lp_alpha_{0.4};

    int seat_index_{-1};
    bool time_align_{true};
    bool targets_ready_{false};

    // Shared phase-coherent crossover banks
    Biquad sub_hp_20_;          // 20 Hz subsonic guard
    LR4 sub_xo_80_;             // 80 Hz LP for Trunk Sub
    LR4 bass_xo_l_200_, bass_xo_r_200_, bass_xo_m_200_;
    LR4 mid_xo_l_3k_,   mid_xo_r_3k_,   mid_xo_m_3k_;
    Biquad woofer_hp_l_40_, woofer_hp_r_40_;
    Biquad hr_hp_l_250_, hr_hp_r_250_;
    Biquad amb_hp_l_300_, amb_hp_r_300_;

    // Ambient decorrelation pre-delay for overhead 3D drivers (avoids vertical comb filtering)
    std::vector<double> amb_delay_l_;
    std::vector<double> amb_delay_r_;
    std::size_t amb_pos_l_{0};
    std::size_t amb_pos_r_{0};

    std::array<SpeakerRuntime, kNumSpeakers> speakers_{};

    // Short glass/dash cabin early reflections (2-12 ms) + short ~0.15 s FDN decay
    static constexpr std::size_t kNumCabinTaps = 6;
    static constexpr std::size_t kNumFdnLines  = 4;
    std::vector<double> er_buf_;
    std::size_t er_pos_{0};
    std::array<CabinTap, kNumCabinTaps> er_taps_{};
    std::array<CabinFdnLine, kNumFdnLines> fdn_{};
};
