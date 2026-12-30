#include "room_reflections.h"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace {
constexpr double kTwoPi = 2.0 * std::numbers::pi;
constexpr double kHalfPi = 0.5 * std::numbers::pi;

inline bool is_prime(std::size_t n) noexcept {
    if (n < 2) return false;
    if (n % 2 == 0) return n == 2;
    for (std::size_t d = 3; d * d <= n; d += 2) {
        if (n % d == 0) return false;
    }
    return true;
}
} // namespace

std::size_t RoomReflections::next_prime(std::size_t n) noexcept {
    std::size_t candidate = std::max<std::size_t>(n, 17);
    if (candidate % 2 == 0) ++candidate;
    while (!is_prime(candidate)) candidate += 2;
    return candidate;
}

double RoomReflections::lp_alpha(double cutoff_hz) const noexcept {
    const double fc = std::clamp(cutoff_hz, 100.0, 0.45 * sample_rate_);
    return std::clamp(1.0 - std::exp(-kTwoPi * fc / sample_rate_), 0.0, 1.0);
}

RoomReflections::RoomReflections(double sample_rate)
    : sample_rate_(std::max(8000.0, sample_rate)) {
    // Smooth 25 ms linear crossfade between Room and Concert modes
    mix_step_ = 1.0 / std::max(1.0, 0.025 * sample_rate_);
    build_room_network(room_net_);
    build_concert_network(concert_net_);
    reset();
}

void RoomReflections::build_room_network(AcousticNetwork& net) const {
    // Intimate ~6m x 5m room: shorter early taps (6-24 ms), short lush decay (~0.38 s RT60)
    constexpr std::array<double, kNumEarlyTaps> kDelaysMs = { 6.2, 10.4, 13.7, 17.3, 21.1, 24.6 };
    constexpr std::array<double, kNumEarlyTaps> kGains    = { 0.28, 0.23, 0.18, 0.14, 0.11, 0.08 };
    constexpr std::array<double, kNumEarlyTaps> kAzDeg    = { -52.0, 48.0, -74.0, 68.0, -28.0, 32.0 };
    constexpr std::array<double, kNumEarlyTaps> kLpHz     = { 7200.0, 6600.0, 6000.0, 5400.0, 5000.0, 4600.0 };

    std::size_t max_er = 1;
    for (std::size_t i = 0; i < kNumEarlyTaps; ++i) {
        const std::size_t d = std::max<std::size_t>(1, static_cast<std::size_t>(std::lround(kDelaysMs[i] * 0.001 * sample_rate_)));
        const double ang = (kAzDeg[i] * (std::numbers::pi / 180.0) + kHalfPi) * 0.5;
        net.taps[i] = {
            d,
            kGains[i],
            std::cos(ang),
            std::sin(ang),
            lp_alpha(kLpHz[i]),
            0.0
        };
        max_er = std::max(max_er, d);
    }
    net.er_buf.assign(max_er + 4, 0.0);
    net.er_pos = 0;

    // 4 mutually prime FDN delays (~29, 37, 43, 53 ms)
    constexpr std::array<double, kNumFdnLines> kFdnMs = { 29.3, 37.1, 43.7, 53.3 };
    constexpr double kRt60Sec = 0.38;
    for (std::size_t i = 0; i < kNumFdnLines; ++i) {
        const std::size_t raw = static_cast<std::size_t>(std::lround(kFdnMs[i] * 0.001 * sample_rate_));
        const std::size_t len = next_prime(raw);
        const double delay_sec = static_cast<double>(len) / sample_rate_;
        const double fb = std::clamp(std::pow(10.0, -3.0 * delay_sec / kRt60Sec), 0.0, 0.92);
        net.fdn[i].buf.assign(len, 0.0);
        net.fdn[i].pos = 0;
        net.fdn[i].feedback = fb;
        net.fdn[i].damp_alpha = lp_alpha(4600.0 - static_cast<double>(i) * 250.0);
        net.fdn[i].damp_state = 0.0;
    }

    net.er_wet = 0.24;
    net.fdn_wet = 0.11;
}

void RoomReflections::build_concert_network(AcousticNetwork& net) const {
    // Spacious ~24m x 18m concert stage: wider early taps (16-54 ms), smooth hall decay (~1.75 s RT60)
    constexpr std::array<double, kNumEarlyTaps> kDelaysMs = { 16.3, 23.1, 31.4, 38.9, 46.2, 53.7 };
    constexpr std::array<double, kNumEarlyTaps> kGains    = { 0.34, 0.29, 0.24, 0.20, 0.16, 0.13 };
    constexpr std::array<double, kNumEarlyTaps> kAzDeg    = { -64.0, 62.0, -82.0, 78.0, -40.0, 42.0 };
    constexpr std::array<double, kNumEarlyTaps> kLpHz     = { 6200.0, 5800.0, 5200.0, 4800.0, 4300.0, 3900.0 };

    std::size_t max_er = 1;
    for (std::size_t i = 0; i < kNumEarlyTaps; ++i) {
        const std::size_t d = std::max<std::size_t>(1, static_cast<std::size_t>(std::lround(kDelaysMs[i] * 0.001 * sample_rate_)));
        const double ang = (kAzDeg[i] * (std::numbers::pi / 180.0) + kHalfPi) * 0.5;
        net.taps[i] = {
            d,
            kGains[i],
            std::cos(ang),
            std::sin(ang),
            lp_alpha(kLpHz[i]),
            0.0
        };
        max_er = std::max(max_er, d);
    }
    net.er_buf.assign(max_er + 4, 0.0);
    net.er_pos = 0;

    // 4 mutually prime FDN delays (~41, 59, 73, 89 ms)
    constexpr std::array<double, kNumFdnLines> kFdnMs = { 41.7, 59.3, 73.1, 89.9 };
    constexpr double kRt60Sec = 1.75;
    for (std::size_t i = 0; i < kNumFdnLines; ++i) {
        const std::size_t raw = static_cast<std::size_t>(std::lround(kFdnMs[i] * 0.001 * sample_rate_));
        const std::size_t len = next_prime(raw);
        const double delay_sec = static_cast<double>(len) / sample_rate_;
        const double fb = std::clamp(std::pow(10.0, -3.0 * delay_sec / kRt60Sec), 0.0, 0.94);
        net.fdn[i].buf.assign(len, 0.0);
        net.fdn[i].pos = 0;
        net.fdn[i].feedback = fb;
        net.fdn[i].damp_alpha = lp_alpha(3600.0 - static_cast<double>(i) * 200.0);
        net.fdn[i].damp_state = 0.0;
    }

    net.er_wet = 0.30;
    net.fdn_wet = 0.22;
}

void RoomReflections::AcousticNetwork::reset() noexcept {
    std::fill(er_buf.begin(), er_buf.end(), 0.0);
    er_pos = 0;
    for (auto& tap : taps) {
        tap.lp_state = 0.0;
    }
    for (auto& line : fdn) {
        std::fill(line.buf.begin(), line.buf.end(), 0.0);
        line.pos = 0;
        line.damp_state = 0.0;
    }
}

StereoFrame RoomReflections::AcousticNetwork::process(double mono_in, double diff_in) noexcept {
    // 1. Early reflections (image-source taps with wall damping LP)
    const std::size_t er_len = er_buf.size();
    er_buf[er_pos] = mono_in;

    double er_l = 0.0;
    double er_r = 0.0;
    for (auto& tap : taps) {
        const std::size_t read_pos = (er_pos + er_len - tap.delay_samples) % er_len;
        const double raw = er_buf[read_pos] * tap.gain;
        tap.lp_state += tap.lp_alpha * (raw - tap.lp_state);
        er_l += tap.lp_state * tap.pan_l;
        er_r += tap.lp_state * tap.pan_r;
    }

    if (++er_pos == er_len) {
        er_pos = 0;
    }

    // 2. 4-channel orthonormal Hadamard FDN late reverb
    std::array<double, kNumFdnLines> d{};
    for (std::size_t i = 0; i < kNumFdnLines; ++i) {
        auto& line = fdn[i];
        const double delayed = line.buf[line.pos];
        line.damp_state += line.damp_alpha * (delayed - line.damp_state);
        d[i] = line.damp_state * line.feedback;
    }

    // Energy-preserving 4x4 Hadamard mix (scale = 0.5)
    const double a = d[0] + d[1];
    const double b = d[0] - d[1];
    const double c = d[2] + d[3];
    const double e = d[2] - d[3];
    const std::array<double, kNumFdnLines> mixed = {
        0.5 * (a + c),
        0.5 * (b + e),
        0.5 * (a - c),
        0.5 * (b - e)
    };

    // Feed stereo-decorrelated inputs into the FDN delay lines
    const double in_l = 0.5 * (mono_in + diff_in);
    const double in_r = 0.5 * (mono_in - diff_in);
    const std::array<double, kNumFdnLines> inject = { in_l, in_r, -in_l, -in_r };

    for (std::size_t i = 0; i < kNumFdnLines; ++i) {
        auto& line = fdn[i];
        line.buf[line.pos] = mixed[i] + 0.35 * inject[i];
        if (++line.pos == line.buf.size()) {
            line.pos = 0;
        }
    }

    // Decorrelated stereo tap-out from FDN outputs
    const double rev_l = 0.5 * (d[0] + d[2]);
    const double rev_r = 0.5 * (d[1] + d[3]);

    return {
        er_l * er_wet + rev_l * fdn_wet,
        er_r * er_wet + rev_r * fdn_wet
    };
}

void RoomReflections::set_mode(AcousticMode mode) noexcept {
    target_mode_ = mode;
}

StereoFrame RoomReflections::process_wet(double left, double right) noexcept {
    // Advance smooth mode crossfade
    const double target_mix = (target_mode_ == AcousticMode::Concert) ? 1.0 : 0.0;
    if (mix_ < target_mix) {
        mix_ = std::min(target_mix, mix_ + mix_step_);
    } else if (mix_ > target_mix) {
        mix_ = std::max(target_mix, mix_ - mix_step_);
    }

    const double mono_in = 0.5 * (left + right);
    const double diff_in = 0.5 * (left - right);

    const StereoFrame room_wet = room_net_.process(mono_in, diff_in);
    const StereoFrame hall_wet = concert_net_.process(mono_in, diff_in);

    return {
        room_wet.left  * (1.0 - mix_) + hall_wet.left  * mix_,
        room_wet.right * (1.0 - mix_) + hall_wet.right * mix_
    };
}

void RoomReflections::reset() noexcept {
    room_net_.reset();
    concert_net_.reset();
    mix_ = (target_mode_ == AcousticMode::Concert) ? 1.0 : 0.0;
}
