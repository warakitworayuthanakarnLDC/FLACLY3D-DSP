#include "yaris_cabin.h"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace {
constexpr double kPi = std::numbers::pi;
constexpr double kHalfPi = 0.5 * std::numbers::pi;
constexpr double kTwoPi = 2.0 * std::numbers::pi;
constexpr double kMaxItdSec = (YarisCabin::kHeadRadiusMeters / YarisCabin::kSpeedOfSoundMps) * (1.0 + kHalfPi);

inline double fold_front_back(double th) noexcept {
    while (th > kPi) th -= kTwoPi;
    while (th < -kPi) th += kTwoPi;
    if (th > kHalfPi) th = kPi - th;
    else if (th < -kHalfPi) th = -kPi - th;
    return th;
}

inline bool is_prime(std::size_t n) noexcept {
    if (n < 2) return false;
    if (n % 2 == 0) return n == 2;
    for (std::size_t d = 3; d * d <= n; d += 2) {
        if (n % d == 0) return false;
    }
    return true;
}

inline std::size_t next_prime(std::size_t n) noexcept {
    std::size_t c = std::max<std::size_t>(n, 17);
    if (c % 2 == 0) ++c;
    while (!is_prime(c)) c += 2;
    return c;
}
} // namespace

void YarisCabin::Biquad::set_lowpass(double sr, double fc, double q) noexcept {
    const double clamped_fc = std::clamp(fc, 10.0, 0.45 * sr);
    const double w0 = kTwoPi * clamped_fc / sr;
    const double cos_w = std::cos(w0);
    const double alpha = std::sin(w0) / (2.0 * q);
    const double inv_a0 = 1.0 / (1.0 + alpha);
    b0 = (1.0 - cos_w) * 0.5 * inv_a0;
    b1 = (1.0 - cos_w) * inv_a0;
    b2 = b0;
    a1 = (-2.0 * cos_w) * inv_a0;
    a2 = (1.0 - alpha) * inv_a0;
}

void YarisCabin::Biquad::set_highpass(double sr, double fc, double q) noexcept {
    const double clamped_fc = std::clamp(fc, 10.0, 0.45 * sr);
    const double w0 = kTwoPi * clamped_fc / sr;
    const double cos_w = std::cos(w0);
    const double alpha = std::sin(w0) / (2.0 * q);
    const double inv_a0 = 1.0 / (1.0 + alpha);
    b0 = (1.0 + cos_w) * 0.5 * inv_a0;
    b1 = -(1.0 + cos_w) * inv_a0;
    b2 = b0;
    a1 = (-2.0 * cos_w) * inv_a0;
    a2 = (1.0 - alpha) * inv_a0;
}

double YarisCabin::Biquad::process(double x) noexcept {
    const double y = b0 * x + z1;
    z1 = b1 * x - a1 * y + z2;
    z2 = b2 * x - a2 * y;
    return y;
}

double YarisCabin::lp_alpha(double cutoff_hz) const noexcept {
    const double fc = std::clamp(cutoff_hz, 20.0, 0.46 * sample_rate_);
    return std::clamp(1.0 - std::exp(-kTwoPi * fc / sample_rate_), 0.0, 1.0);
}

YarisCabin::YarisCabin(double sample_rate)
    : sample_rate_(std::max(8000.0, sample_rate)) {
    smooth_coeff_ = 1.0 - std::exp(-1.0 / (0.012 * sample_rate_));
    elev_lp_alpha_ = lp_alpha(3800.0);

    const double max_itd_samples = kMaxItdSec * sample_rate_;
    base_delay_ = std::ceil(0.5 * max_itd_samples) + 6.0;

    // Max Yaris interior diagonal is ~2.4 m (~7.0 ms); allocate 12 ms margin
    const std::size_t delay_len = static_cast<std::size_t>(
        std::ceil(base_delay_ + 0.012 * sample_rate_ + max_itd_samples)) + 16;

    for (auto& rt : speakers_) {
        rt.delay_buf.assign(delay_len, 0.0);
        rt.write_pos = 0;
    }

    init_reflections();
    set_config(0, false, false); // Driver (RHD), Time Alignment OFF, Hatchback
    reset();
}

void YarisCabin::init_reflections() {
    // Very short, tight early reflections (2-8 ms) for compact hatchback interior
    constexpr std::array<double, kNumTaps> kDelaysMs = { 2.1, 3.2, 4.3, 5.5, 6.7, 7.9 };
    constexpr std::array<double, kNumTaps> kGains    = { 0.25, 0.20, 0.16, 0.13, 0.10, 0.07 };
    constexpr std::array<double, kNumTaps> kAzDeg    = { -62.0, 58.0, -78.0, 74.0, -36.0, 40.0 };
    constexpr std::array<double, kNumTaps> kLpHz     = { 5800.0, 5200.0, 4800.0, 4300.0, 3900.0, 3500.0 };

    std::size_t max_er = 1;
    for (std::size_t i = 0; i < kNumTaps; ++i) {
        const std::size_t d = std::max<std::size_t>(
            1, static_cast<std::size_t>(std::lround(kDelaysMs[i] * 0.001 * sample_rate_)));
        const double ang = (kAzDeg[i] * (kPi / 180.0) + kHalfPi) * 0.5;
        er_taps_[i] = { d, kGains[i], std::cos(ang), std::sin(ang), lp_alpha(kLpHz[i]), 0.0 };
        max_er = std::max(max_er, d);
    }
    er_buf_.assign(max_er + 4, 0.0);
    er_pos_ = 0;

    // Tight ~0.13 s decay tail via 4-channel orthonormal Hadamard FDN
    constexpr std::array<double, kNumFdnLines> kFdnMs = { 10.7, 13.9, 17.3, 22.7 };
    constexpr double kRt60Sec = 0.13;
    for (std::size_t i = 0; i < kNumFdnLines; ++i) {
        const std::size_t len = next_prime(static_cast<std::size_t>(std::lround(kFdnMs[i] * 0.001 * sample_rate_)));
        const double d_sec = static_cast<double>(len) / sample_rate_;
        fdn_[i].buf.assign(len, 0.0);
        fdn_[i].pos = 0;
        fdn_[i].feedback = std::clamp(std::pow(10.0, -3.0 * d_sec / kRt60Sec), 0.0, 0.72);
        fdn_[i].damp_alpha = lp_alpha(3400.0 - static_cast<double>(i) * 200.0);
        fdn_[i].damp_state = 0.0;
    }
}

void YarisCabin::set_config(int seat_index, bool time_align, bool rear_deck) noexcept {
    const int clamped_seat = std::clamp(seat_index, 0, static_cast<int>(kNumSeats) - 1);
    if (targets_ready_ && clamped_seat == seat_index_ &&
        time_align == time_align_ && rear_deck == rear_deck_) {
        return;
    }
    const bool variant_changed = (!targets_ready_ || rear_deck != rear_deck_);
    seat_index_ = clamped_seat;
    time_align_ = time_align;
    rear_deck_  = rear_deck;

    if (variant_changed) {
        const auto& spks = speakers_for(rear_deck_);
        for (std::size_t i = 0; i < kNumSpeakers; ++i) {
            speakers_[i].hp_band.set_highpass(sample_rate_, spks[i].min_hz);
            speakers_[i].lp_band.set_lowpass(sample_rate_, spks[i].max_hz);
        }
    }

    recompute_targets();
    targets_ready_ = true;
}

void YarisCabin::recompute_targets() noexcept {
    const SeatPos& seat = kSeats[seat_index_];
    const auto& spks = speakers_for(rear_deck_);

    double r_max = 0.0;
    std::array<double, kNumSpeakers> dists{};
    for (std::size_t i = 0; i < kNumSpeakers; ++i) {
        const double dx = spks[i].x - seat.x;
        const double dy = spks[i].y - seat.y;
        const double dz = spks[i].z - seat.z;
        const double r = std::max(0.08, std::sqrt(dx * dx + dy * dy + dz * dz));
        dists[i] = r;
        r_max = std::max(r_max, r);
    }

    constexpr double kRefDist = 0.55;
    for (std::size_t i = 0; i < kNumSpeakers; ++i) {
        const auto& sp = spks[i];
        auto& rt = speakers_[i];

        const double dx = sp.x - seat.x;
        const double dy = sp.y - seat.y;
        const double dz = sp.z - seat.z;
        const double horiz = std::hypot(dx, dy);
        const double r = dists[i];

        const double theta = (horiz < 1e-9) ? 0.0 : std::atan2(dx, dy);
        const double elev_phi = std::atan2(dz, std::max(horiz, 1e-6));
        const double lat = fold_front_back(theta);

        // Time Alignment OFF by default (raw physical arrival delay r / 343)
        const double prop_sec = time_align_
            ? ((r_max - r) / kSpeedOfSoundMps)
            : (r / kSpeedOfSoundMps);

        const double itd_sec = (kHeadRadiusMeters / kSpeedOfSoundMps) * (std::sin(lat) + lat);
        const double max_d = static_cast<double>(rt.delay_buf.size() - 4);
        rt.tgt_delay_l = std::clamp(base_delay_ + (prop_sec + 0.5 * itd_sec) * sample_rate_, 1.0, max_d);
        rt.tgt_delay_r = std::clamp(base_delay_ + (prop_sec - 0.5 * itd_sec) * sample_rate_, 1.0, max_d);

        // Stronger distance drop than S-Class to evoke raw basic 4-speaker cabin imaging
        const double pan_angle = (lat + kHalfPi) * 0.5;
        const double g_dist = std::pow(kRefDist / std::max(r, kRefDist), 0.72);
        const double g_total = g_dist * sp.trim;
        rt.tgt_gain_l = std::cos(pan_angle) * g_total;
        rt.tgt_gain_r = std::sin(pan_angle) * g_total;

        // Head shadow LP
        const double shadow = std::abs(std::sin(lat));
        const double alpha_far = lp_alpha(18000.0 * std::pow(2000.0 / 18000.0, shadow));
        const double alpha_near = lp_alpha(20000.0);
        if (lat >= 0.0) {
            rt.tgt_shadow_l = alpha_far;
            rt.tgt_shadow_r = alpha_near;
        } else {
            rt.tgt_shadow_l = alpha_near;
            rt.tgt_shadow_r = alpha_far;
        }

        const double rear_amt = std::max(0.0, -std::cos(theta));
        rt.tgt_rear_alpha = lp_alpha(20000.0 * std::pow(6800.0 / 20000.0, rear_amt));

        // Lower-door speaker elevation softening driven by sin(elev_phi)
        const double s_elev = std::sin(elev_phi);
        rt.tgt_elev_tilt = (s_elev >= 0.0) ? (0.28 * s_elev) : (0.34 * s_elev);
    }
}

void YarisCabin::reset() noexcept {
    for (auto& rt : speakers_) {
        rt.hp_band.reset();
        rt.lp_band.reset();
        std::fill(rt.delay_buf.begin(), rt.delay_buf.end(), 0.0);
        rt.write_pos   = 0;
        rt.lp_rear     = 0.0;
        rt.lp_elev     = 0.0;
        rt.lp_shadow_l = 0.0;
        rt.lp_shadow_r = 0.0;
        rt.delay_l     = rt.tgt_delay_l;
        rt.delay_r     = rt.tgt_delay_r;
        rt.gain_l      = rt.tgt_gain_l;
        rt.gain_r      = rt.tgt_gain_r;
        rt.shadow_l    = rt.tgt_shadow_l;
        rt.shadow_r    = rt.tgt_shadow_r;
        rt.rear_alpha  = rt.tgt_rear_alpha;
        rt.elev_tilt   = rt.tgt_elev_tilt;
    }

    std::fill(er_buf_.begin(), er_buf_.end(), 0.0);
    er_pos_ = 0;
    for (auto& tap : er_taps_) tap.lp_state = 0.0;
    for (auto& line : fdn_) {
        std::fill(line.buf.begin(), line.buf.end(), 0.0);
        line.pos = 0;
        line.damp_state = 0.0;
    }
}

double YarisCabin::read_hermite(const std::vector<double>& buf, std::size_t write_pos, double delay) noexcept {
    const std::size_t size = buf.size();
    const double clamped = std::clamp(delay, 1.0, static_cast<double>(size - 4));
    const std::size_t idx = static_cast<std::size_t>(clamped);
    const double frac = clamped - static_cast<double>(idx);

    auto at = [&](std::size_t offset) noexcept -> double {
        return buf[(write_pos + size - (offset % size)) % size];
    };

    const double y0 = at(idx - 1);
    const double y1 = at(idx);
    const double y2 = at(idx + 1);
    const double y3 = at(idx + 2);

    const double c0 = y1;
    const double c1 = 0.5 * (y2 - y0);
    const double c2 = y0 - 2.5 * y1 + 2.0 * y2 - 0.5 * y3;
    const double c3 = 0.5 * (y3 - y0) + 1.5 * (y1 - y2);
    return ((c3 * frac + c2) * frac + c1) * frac + c0;
}

StereoFrame YarisCabin::process_speaker(double input, SpeakerRuntime& rt) noexcept {
    const double k = smooth_coeff_;
    rt.delay_l    += k * (rt.tgt_delay_l    - rt.delay_l);
    rt.delay_r    += k * (rt.tgt_delay_r    - rt.delay_r);
    rt.gain_l     += k * (rt.tgt_gain_l     - rt.gain_l);
    rt.gain_r     += k * (rt.tgt_gain_r     - rt.gain_r);
    rt.shadow_l   += k * (rt.tgt_shadow_l   - rt.shadow_l);
    rt.shadow_r   += k * (rt.tgt_shadow_r   - rt.shadow_r);
    rt.rear_alpha += k * (rt.tgt_rear_alpha - rt.rear_alpha);
    rt.elev_tilt  += k * (rt.tgt_elev_tilt  - rt.elev_tilt);

    // Full-range driver bandwidth limit (no crossover split between speakers)
    const double band = rt.lp_band.process(rt.hp_band.process(input));

    // Elevation tilt (low door speakers sound distinctly below ear level)
    rt.lp_elev += elev_lp_alpha_ * (band - rt.lp_elev);
    const double tilted = band + rt.elev_tilt * (band - rt.lp_elev);

    rt.lp_rear += rt.rear_alpha * (tilted - rt.lp_rear);

    rt.delay_buf[rt.write_pos] = rt.lp_rear;
    const double raw_l = read_hermite(rt.delay_buf, rt.write_pos, rt.delay_l);
    const double raw_r = read_hermite(rt.delay_buf, rt.write_pos, rt.delay_r);
    if (++rt.write_pos == rt.delay_buf.size()) rt.write_pos = 0;

    rt.lp_shadow_l += rt.shadow_l * (raw_l - rt.lp_shadow_l);
    rt.lp_shadow_r += rt.shadow_r * (raw_r - rt.lp_shadow_r);

    return {
        rt.lp_shadow_l * rt.gain_l,
        rt.lp_shadow_r * rt.gain_r
    };
}

StereoFrame YarisCabin::process_reflections(double mono_in, double diff_in) noexcept {
    const std::size_t er_len = er_buf_.size();
    er_buf_[er_pos_] = mono_in;

    double er_l = 0.0;
    double er_r = 0.0;
    for (auto& tap : er_taps_) {
        const std::size_t read_pos = (er_pos_ + er_len - tap.delay_samples) % er_len;
        const double raw = er_buf_[read_pos] * tap.gain;
        tap.lp_state += tap.lp_alpha * (raw - tap.lp_state);
        er_l += tap.lp_state * tap.pan_l;
        er_r += tap.lp_state * tap.pan_r;
    }
    if (++er_pos_ == er_len) er_pos_ = 0;

    std::array<double, kNumFdnLines> d{};
    for (std::size_t i = 0; i < kNumFdnLines; ++i) {
        auto& line = fdn_[i];
        const double delayed = line.buf[line.pos];
        line.damp_state += line.damp_alpha * (delayed - line.damp_state);
        d[i] = line.damp_state * line.feedback;
    }

    const double a = d[0] + d[1];
    const double b = d[0] - d[1];
    const double c = d[2] + d[3];
    const double e = d[2] - d[3];
    const std::array<double, kNumFdnLines> mixed = {
        0.5 * (a + c), 0.5 * (b + e), 0.5 * (a - c), 0.5 * (b - e)
    };

    const double in_l = 0.5 * (mono_in + diff_in);
    const double in_r = 0.5 * (mono_in - diff_in);
    const std::array<double, kNumFdnLines> inject = { in_l, in_r, -in_l, -in_r };
    for (std::size_t i = 0; i < kNumFdnLines; ++i) {
        auto& line = fdn_[i];
        line.buf[line.pos] = mixed[i] + 0.35 * inject[i];
        if (++line.pos == line.buf.size()) line.pos = 0;
    }

    const double rev_l = 0.5 * (d[0] + d[2]);
    const double rev_r = 0.5 * (d[1] + d[3]);
    return {
        er_l * 0.22 + rev_l * 0.08,
        er_r * 0.22 + rev_r * 0.08
    };
}

StereoFrame YarisCabin::process_frame(double left, double right) noexcept {
    const auto& spks = speakers_for(rear_deck_);
    double out_l = 0.0;
    double out_r = 0.0;
    for (std::size_t i = 0; i < kNumSpeakers; ++i) {
        const StereoFrame f = process_speaker(spks[i].is_right ? right : left, speakers_[i]);
        out_l += f.left;
        out_r += f.right;
    }

    const double mid  = 0.5 * (left + right);
    const double diff = 0.5 * (left - right);
    const StereoFrame wet = process_reflections(mid, diff);

    constexpr double kYarisMasterTrim = 0.72;
    return {
        out_l * kYarisMasterTrim + wet.left,
        out_r * kYarisMasterTrim + wet.right
    };
}
