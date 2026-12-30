#pragma once

#include "ms_matrix.h"

#include <array>
#include <cstddef>
#include <vector>

enum class AcousticMode : int {
    Room    = 0,
    Concert = 1
};

// Zero-allocation-per-sample IEEE 754 f64 early reflections + 4-channel Hadamard FDN
// late reverb engine. Runs pre-allocated Room and Concert networks with a smooth
// 25 ms crossfade so switching modes during live playback never clicks.
class RoomReflections {
public:
    static constexpr std::size_t kNumEarlyTaps = 6;
    static constexpr std::size_t kNumFdnLines  = 4;

    explicit RoomReflections(double sample_rate = 44100.0);

    void set_mode(AcousticMode mode) noexcept;
    AcousticMode mode() const noexcept { return target_mode_; }

    // Process dry stereo feed (typically pre-distance-attenuated or direct binaural feed)
    // and return the wet stereo reflection + hall reverb contribution.
    StereoFrame process_wet(double left, double right) noexcept;

    void reset() noexcept;

private:
    struct EarlyTap {
        std::size_t delay_samples{1};
        double gain{0.0};
        double pan_l{0.7071};
        double pan_r{0.7071};
        double lp_alpha{0.5};
        double lp_state{0.0};
    };

    struct FdnLine {
        std::vector<double> buf;
        std::size_t pos{0};
        double feedback{0.5};
        double damp_alpha{0.5};
        double damp_state{0.0};
    };

    struct AcousticNetwork {
        // Early reflection shared mono-summed delay buffer
        std::vector<double> er_buf;
        std::size_t er_pos{0};
        std::array<EarlyTap, kNumEarlyTaps> taps{};

        // 4-channel orthonormal Hadamard FDN
        std::array<FdnLine, kNumFdnLines> fdn{};
        double er_wet{0.25};
        double fdn_wet{0.10};

        void reset() noexcept;
        StereoFrame process(double mono_in, double diff_in) noexcept;
    };

    static std::size_t next_prime(std::size_t n) noexcept;
    double lp_alpha(double cutoff_hz) const noexcept;
    void build_room_network(AcousticNetwork& net) const;
    void build_concert_network(AcousticNetwork& net) const;

    double sample_rate_{44100.0};
    AcousticMode target_mode_{AcousticMode::Room};
    double mix_{0.0};       // 0.0 = Room, 1.0 = Concert
    double mix_step_{0.001};

    AcousticNetwork room_net_{};
    AcousticNetwork concert_net_{};
};
