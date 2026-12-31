#include "ferrari_458.h"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace {
constexpr double kPi = std::numbers::pi;
constexpr double kHalfPi = 0.5 * std::numbers::pi;
constexpr double kTwoPi = 2.0 * std::numbers::pi;
constexpr double kMaxItdSec = (Ferrari458Cabin::kHeadRadiusMeters / Ferrari458Cabin::kSpeedOfSoundMps) * (1.0 + kHalfPi);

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

void Ferrari458Cabin::Biquad::set_lowpass(double sr, double fc, double q) noexcept {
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

void Ferrari458Cabin::Biquad::set_highpass(double sr, double fc, double q) noexcept {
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

void Ferrari458Cabin::Biquad::set_lowshelf(double sr, double fc, double gain_db, double q) noexcept {
    // RBJ Audio EQ Cookbook low-shelf filter
    const double A = std::pow(10.0, gain_db / 40.0);
    const double w0 = kTwoPi * std::clamp(fc, 15.0, 0.4 * sr) / sr;
    const double cos_w = std::cos(w0);
    const double sin_w = std::sin(w0);
    const double alpha = sin_w / (2.0 * q);
    const double two_sqrtA_alpha = 2.0 * std::sqrt(A) * alpha;

    const double a0 = (A + 1.0) + (A - 1.0) * cos_w + two_sqrtA_alpha;
    const double inv_a0 = 1.0 / a0;
    b0 = (A * ((A + 1.0) - (A - 1.0) * cos_w + two_sqrtA_alpha)) * inv_a0;
    b1 = (2.0 * A * ((A - 1.0) - (A + 1.0) * cos_w)) * inv_a0;
    b2 = (A * ((A + 1.0) - (A - 1.0) * cos_w - two_sqrtA_alpha)) * inv_a0;
    a1 = (-2.0 * ((A - 1.0) + (A + 1.0) * cos_w)) * inv_a0;
    a2 = ((A + 1.0) + (A - 1.0) * cos_w - two_sqrtA_alpha) * inv_a0;
}

double Ferrari458Cabin::Biquad::process(double x) noexcept {
    const double y = b0 * x + z1;
    z1 = b1 * x - a1 * y + z2;
    z2 = b2 * x - a2 * y;
    return y;
}

void Ferrari458Cabin::LR4::configure(double sr, double fc) noexcept {
    lp1.set_lowpass(sr, fc);
    lp2.set_lowpass(sr, fc);
    hp1.set_highpass(sr, fc);
    hp2.set_highpass(sr, fc);
}

void Ferrari458Cabin::LR4::split(double x, double& low, double& high) noexcept {
    low  = lp2.process(lp1.process(x));
    high = hp2.process(hp1.process(x));
}

double Ferrari458Cabin::lp_alpha(double cutoff_hz) const noexcept {
    const double fc = std::clamp(cutoff_hz, 20.0, 0.46 * sample_rate_);
    return std::clamp(1.0 - std::exp(-kTwoPi * fc / sample_rate_), 0.0, 1.0);
}

Ferrari458Cabin::Ferrari458Cabin(double sample_rate)
    : sample_rate_(std::max(8000.0, sample_rate)) {
    smooth_coeff_ = 1.0 - std::exp(-1.0 / (0.012 * sample_rate_));
    elev_lp_alpha_ = lp_alpha(3800.0);
    // ~50 ms smooth roof crossfade (Top Up <-> Top Down)
    top_mix_step_ = 1.0 / std::max(1.0, 0.050 * sample_rate_);

    const double max_itd_samples = kMaxItdSec * sample_rate_;
    base_delay_ = std::ceil(0.5 * max_itd_samples) + 6.0;

    // Max 458 cockpit diagonal is ~1.7 m (~5.0 ms); allocate 10 ms margin
    const std::size_t delay_len = static_cast<std::size_t>(
        std::ceil(base_delay_ + 0.010 * sample_rate_ + max_itd_samples)) + 16;

    for (auto& rt : speakers_) {
        rt.delay_buf.assign(delay_len, 0.0);
        rt.write_pos = 0;
    }

    // JBL 6.5" door woofer roll-off (no subwoofer box) + LR4 splits at 250 Hz and 3200 Hz
    woof_hp_l_45_.set_highpass(sample_rate_, 45.0);
    woof_hp_r_45_.set_highpass(sample_rate_, 45.0);
    xo_l_250_.configure(sample_rate_, 250.0);
    xo_r_250_.configure(sample_rate_, 250.0);
    xo_m_250_.configure(sample_rate_, 250.0);
    xo_l_3k2_.configure(sample_rate_, 3200.0);
    xo_r_3k2_.configure(sample_rate_, 3200.0);
    xo_m_3k2_.configure(sample_rate_, 3200.0);
    rear_hp_l_180_.set_highpass(sample_rate_, 180.0);
    rear_hp_r_180_.set_highpass(sample_rate_, 180.0);
    rear_lp_l_3k2_.set_lowpass(sample_rate_, 3200.0);
    rear_lp_r_3k2_.set_lowpass(sample_rate_, 3200.0);

    // Cabin pressure shelves:
    //   Top Up:   +4.0 dB below 85 Hz (sealed hardtop bass reinforcement)
    //   Top Down: -1.5 dB below 70 Hz (open-air bass loss)
    shelf_up_l_.set_lowshelf(sample_rate_, 85.0,  4.0);
    shelf_up_r_.set_lowshelf(sample_rate_, 85.0,  4.0);
    shelf_dn_l_.set_lowshelf(sample_rate_, 70.0, -1.5);
    shelf_dn_r_.set_lowshelf(sample_rate_, 70.0, -1.5);

    init_reflections();
    set_config(0, true, false); // Driver RHD, Time Alignment ON, Top Up
    reset();
}

void Ferrari458Cabin::init_reflections() {
    // Tight 2-seat cockpit early reflections (1.5-6.0 ms):
    //   3 non-roof bounces (windshield, side door glass, rear firewall)
    //   3 roof bounces (z = +0.38 m retractable hardtop headliner)
    constexpr std::array<double, kNumTaps> kDelaysMs = { 1.7, 2.9, 4.1,   2.3, 3.8, 5.6 };
    constexpr std::array<double, kNumTaps> kGains    = { 0.24, 0.19, 0.15, 0.22, 0.17, 0.13 };
    constexpr std::array<double, kNumTaps> kAzDeg    = { -52.0, 56.0, -18.0, -32.0, 34.0, 12.0 };
    constexpr std::array<double, kNumTaps> kLpHz     = { 7600.0, 6800.0, 6000.0, 6200.0, 5600.0, 5000.0 };
    constexpr std::array<bool,   kNumTaps> kIsRoof   = { false, false, false, true, true, true };

    std::size_t max_er = 1;
    for (std::size_t i = 0; i < kNumTaps; ++i) {
        const std::size_t d = std::max<std::size_t>(
            1, static_cast<std::size_t>(std::lround(kDelaysMs[i] * 0.001 * sample_rate_)));
        const double ang = (kAzDeg[i] * (kPi / 180.0) + kHalfPi) * 0.5;
        er_taps_[i] = { d, kGains[i], std::cos(ang), std::sin(ang), lp_alpha(kLpHz[i]), 0.0, kIsRoof[i] };
        max_er = std::max(max_er, d);
    }
    er_buf_.assign(max_er + 4, 0.0);
    er_pos_ = 0;

    // 4-channel orthonormal Hadamard FDN:
    //   Top Up:   ~0.12 s intimate sealed cockpit decay
    //   Top Down: ~0.03 s near-zero open-air sky absorption
    constexpr std::array<double, kNumFdnLines> kFdnMs = { 9.7, 12.3, 15.7, 19.3 };
    constexpr double kRt60Up   = 0.12;
    constexpr double kRt60Down = 0.03;
    for (std::size_t i = 0; i < kNumFdnLines; ++i) {
        const std::size_t len = next_prime(static_cast<std::size_t>(std::lround(kFdnMs[i] * 0.001 * sample_rate_)));
        const double d_sec = static_cast<double>(len) / sample_rate_;
        fdn_[i].buf.assign(len, 0.0);
        fdn_[i].pos = 0;
        fdn_[i].fb_top_up   = std::clamp(std::pow(10.0, -3.0 * d_sec / kRt60Up),   0.0, 0.72);
        fdn_[i].fb_top_down = std::clamp(std::pow(10.0, -3.0 * d_sec / kRt60Down), 0.0, 0.25);
        fdn_[i].damp_alpha  = lp_alpha(4000.0 - static_cast<double>(i) * 250.0);
        fdn_[i].damp_state  = 0.0;
    }
}

void Ferrari458Cabin::set_config(int seat_index, bool time_align, bool top_down) noexcept {
    const int clamped_seat = std::clamp(seat_index, 0, static_cast<int>(kNumSeats) - 1);
    top_down_ = top_down;
    if (targets_ready_ && clamped_seat == seat_index_ && time_align == time_align_) {
        return;
    }
    seat_index_ = clamped_seat;
    time_align_ = time_align;
    recompute_targets();
    targets_ready_ = true;
}

void Ferrari458Cabin::recompute_targets() noexcept {
    const SeatPos& seat = kSeats[seat_index_];

    double r_max = 0.0;
    std::array<double, kNumSpeakers> dists{};
    for (std::size_t i = 0; i < kNumSpeakers; ++i) {
        const auto& sp = kSpeakers[i];
        const double dx = sp.x - seat.x;
        const double dy = sp.y - seat.y;
        const double dz = sp.z - seat.z;
        const double r = std::max(0.08, std::sqrt(dx * dx + dy * dy + dz * dz));
        dists[i] = r;
        r_max = std::max(r_max, r);
    }

    constexpr double kRefDist = 0.45;
    for (std::size_t i = 0; i < kNumSpeakers; ++i) {
        const auto& sp = kSpeakers[i];
        auto& rt = speakers_[i];

        const double dx = sp.x - seat.x;
        const double dy = sp.y - seat.y;
        const double dz = sp.z - seat.z;
        const double horiz = std::hypot(dx, dy);
        const double r = dists[i];

        const double theta = (horiz < 1e-9) ? 0.0 : std::atan2(dx, dy);
        const double elev_phi = std::atan2(dz, std::max(horiz, 1e-6));
        const double lat = fold_front_back(theta);

        const double prop_sec = time_align_
            ? ((r_max - r) / kSpeedOfSoundMps)
            : (r / kSpeedOfSoundMps);

        const double itd_sec = (kHeadRadiusMeters / kSpeedOfSoundMps) * (std::sin(lat) + lat);
        const double max_d = static_cast<double>(rt.delay_buf.size() - 4);
        rt.tgt_delay_l = std::clamp(base_delay_ + (prop_sec + 0.5 * itd_sec) * sample_rate_, 1.0, max_d);
        rt.tgt_delay_r = std::clamp(base_delay_ + (prop_sec - 0.5 * itd_sec) * sample_rate_, 1.0, max_d);

        const double pan_angle = (lat + kHalfPi) * 0.5;
        const double g_dist = std::pow(kRefDist / std::max(r, kRefDist), 0.55);
        const double g_total = g_dist * sp.trim;
        rt.tgt_gain_l = std::cos(pan_angle) * g_total;
        rt.tgt_gain_r = std::sin(pan_angle) * g_total;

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
        rt.tgt_rear_alpha = lp_alpha(20000.0 * std::pow(7200.0 / 20000.0, rear_amt));

        const double s_elev = std::sin(elev_phi);
        rt.tgt_elev_tilt = (s_elev >= 0.0) ? (0.30 * s_elev) : (0.24 * s_elev);
    }
}

void Ferrari458Cabin::reset() noexcept {
    woof_hp_l_45_.reset();  woof_hp_r_45_.reset();
    xo_l_250_.reset(); xo_r_250_.reset(); xo_m_250_.reset();
    xo_l_3k2_.reset(); xo_r_3k2_.reset(); xo_m_3k2_.reset();
    rear_hp_l_180_.reset(); rear_hp_r_180_.reset();
    rear_lp_l_3k2_.reset(); rear_lp_r_3k2_.reset();
    shelf_up_l_.reset(); shelf_up_r_.reset();
    shelf_dn_l_.reset(); shelf_dn_r_.reset();

    for (auto& rt : speakers_) {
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
    top_mix_ = top_down_ ? 1.0 : 0.0;
}

double Ferrari458Cabin::read_hermite(const std::vector<double>& buf, std::size_t write_pos, double delay) noexcept {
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

StereoFrame Ferrari458Cabin::process_speaker(double input, SpeakerRuntime& rt) noexcept {
    const double k = smooth_coeff_;
    rt.delay_l    += k * (rt.tgt_delay_l    - rt.delay_l);
    rt.delay_r    += k * (rt.tgt_delay_r    - rt.delay_r);
    rt.gain_l     += k * (rt.tgt_gain_l     - rt.gain_l);
    rt.gain_r     += k * (rt.tgt_gain_r     - rt.gain_r);
    rt.shadow_l   += k * (rt.tgt_shadow_l   - rt.shadow_l);
    rt.shadow_r   += k * (rt.tgt_shadow_r   - rt.shadow_r);
    rt.rear_alpha += k * (rt.tgt_rear_alpha - rt.rear_alpha);
    rt.elev_tilt  += k * (rt.tgt_elev_tilt  - rt.elev_tilt);

    rt.lp_elev += elev_lp_alpha_ * (input - rt.lp_elev);
    const double tilted = input + rt.elev_tilt * (input - rt.lp_elev);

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

StereoFrame Ferrari458Cabin::process_reflections(double mono_in, double diff_in, double top_mix) noexcept {
    // Non-roof taps attenuate by -6 dB (0.501187) when Top Down; roof taps mute completely (0.0)
    constexpr double kOpenAirNonRoofScale = 0.5011872336272722; // 10^(-6/20)
    const double roof_scale     = 1.0 - top_mix;
    const double non_roof_scale = 1.0 - top_mix * (1.0 - kOpenAirNonRoofScale);

    const std::size_t er_len = er_buf_.size();
    er_buf_[er_pos_] = mono_in;

    double er_l = 0.0;
    double er_r = 0.0;
    for (auto& tap : er_taps_) {
        const std::size_t read_pos = (er_pos_ + er_len - tap.delay_samples) % er_len;
        const double gain_scale = tap.is_roof ? roof_scale : non_roof_scale;
        const double raw = er_buf_[read_pos] * tap.base_gain * gain_scale;
        tap.lp_state += tap.lp_alpha * (raw - tap.lp_state);
        er_l += tap.lp_state * tap.pan_l;
        er_r += tap.lp_state * tap.pan_r;
    }
    if (++er_pos_ == er_len) er_pos_ = 0;

    // 4-channel orthonormal Hadamard FDN (smoothly morphs RT60 from ~0.12 s -> ~0.03 s)
    std::array<double, kNumFdnLines> d{};
    for (std::size_t i = 0; i < kNumFdnLines; ++i) {
        auto& line = fdn_[i];
        const double delayed = line.buf[line.pos];
        line.damp_state += line.damp_alpha * (delayed - line.damp_state);
        const double fb = line.fb_top_up * (1.0 - top_mix) + line.fb_top_down * top_mix;
        d[i] = line.damp_state * fb;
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

    // Also pull down late reverb wet slightly when Top Down for unmistakable open-air dryness
    const double fdn_wet = 0.08 * (1.0 - top_mix) + 0.015 * top_mix;
    const double rev_l = 0.5 * (d[0] + d[2]);
    const double rev_r = 0.5 * (d[1] + d[3]);
    return {
        er_l * 0.18 + rev_l * fdn_wet,
        er_r * 0.18 + rev_r * fdn_wet
    };
}

StereoFrame Ferrari458Cabin::process_frame(double left, double right) noexcept {
    // 1. Advance ~50 ms smooth Top Up <-> Top Down transition
    const double target_top = top_down_ ? 1.0 : 0.0;
    if (top_mix_ < target_top) {
        top_mix_ = std::min(target_top, top_mix_ + top_mix_step_);
    } else if (top_mix_ > target_top) {
        top_mix_ = std::max(target_top, top_mix_ - top_mix_step_);
    }

    const double mid  = 0.5 * (left + right);
    const double diff = 0.5 * (left - right);

    // 2. Shared LR4 / Butterworth band splits
    double low_l = 0.0, hi_l_250 = 0.0;
    double low_r = 0.0, hi_r_250 = 0.0;
    double low_m = 0.0, hi_m_250 = 0.0;
    xo_l_250_.split(left, low_l, hi_l_250);
    xo_r_250_.split(right, low_r, hi_r_250);
    xo_m_250_.split(mid, low_m, hi_m_250);
    (void)low_m;

    const double woof_l = woof_hp_l_45_.process(low_l);
    const double woof_r = woof_hp_r_45_.process(low_r);

    double mid_l = 0.0, tw_l = 0.0;
    double mid_r = 0.0, tw_r = 0.0;
    double mid_m = 0.0, tw_m = 0.0;
    xo_l_3k2_.split(hi_l_250, mid_l, tw_l);
    xo_r_3k2_.split(hi_r_250, mid_r, tw_r);
    xo_m_3k2_.split(hi_m_250, mid_m, tw_m);

    const double rear_mid_l = rear_lp_l_3k2_.process(rear_hp_l_180_.process(left));
    const double rear_mid_r = rear_lp_r_3k2_.process(rear_hp_r_180_.process(right));

    // 3. Route to all 11 3D JBL drivers
    double sum_l = 0.0;
    double sum_r = 0.0;
    auto mix = [&](std::size_t idx, double sig) noexcept {
        const StereoFrame f = process_speaker(sig, speakers_[idx]);
        sum_l += f.left;
        sum_r += f.right;
    };

    mix(0, woof_l);
    mix(1, woof_r);
    mix(2, mid_l);
    mix(3, mid_r);
    mix(4, mid_m);
    mix(5, tw_l);
    mix(6, tw_r);
    mix(7, rear_mid_l);
    mix(8, rear_mid_r);
    mix(9, tw_l);
    mix(10, tw_r);

    // 4. Short cockpit reflections (roof taps + FDN morph smoothly with top_mix_)
    const StereoFrame wet = process_reflections(mid, diff, top_mix_);
    constexpr double k458MasterTrim = 0.90;
    const double raw_l = sum_l * k458MasterTrim + wet.left;
    const double raw_r = sum_r * k458MasterTrim + wet.right;

    // 5. Parallel cabin-pressure low-shelf EQ crossfade (zero coefficient glitches!)
    const double up_l = shelf_up_l_.process(raw_l);
    const double up_r = shelf_up_r_.process(raw_r);
    const double dn_l = shelf_dn_l_.process(raw_l);
    const double dn_r = shelf_dn_r_.process(raw_r);

    return {
        up_l * (1.0 - top_mix_) + dn_l * top_mix_,
        up_r * (1.0 - top_mix_) + dn_r * top_mix_
    };
}
