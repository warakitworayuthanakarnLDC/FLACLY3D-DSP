#include "sclass_cabin.h"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace {
constexpr double kPi = std::numbers::pi;
constexpr double kHalfPi = 0.5 * std::numbers::pi;
constexpr double kTwoPi = 2.0 * std::numbers::pi;
constexpr double kMaxItdSec = (SClassCabin::kHeadRadiusMeters / SClassCabin::kSpeedOfSoundMps) * (1.0 + kHalfPi);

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

// --- Biquad (RBJ Butterworth, Direct Form II Transposed, f64) ---
void SClassCabin::Biquad::set_lowpass(double sr, double fc, double q) noexcept {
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

void SClassCabin::Biquad::set_highpass(double sr, double fc, double q) noexcept {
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

double SClassCabin::Biquad::process(double x) noexcept {
    const double y = b0 * x + z1;
    z1 = b1 * x - a1 * y + z2;
    z2 = b2 * x - a2 * y;
    return y;
}

void SClassCabin::LR4::configure(double sr, double fc) noexcept {
    lp1.set_lowpass(sr, fc);
    lp2.set_lowpass(sr, fc);
    hp1.set_highpass(sr, fc);
    hp2.set_highpass(sr, fc);
}

void SClassCabin::LR4::split(double x, double& low, double& high) noexcept {
    low  = lp2.process(lp1.process(x));
    high = hp2.process(hp1.process(x));
}

double SClassCabin::lp_alpha(double cutoff_hz) const noexcept {
    const double fc = std::clamp(cutoff_hz, 20.0, 0.46 * sample_rate_);
    return std::clamp(1.0 - std::exp(-kTwoPi * fc / sample_rate_), 0.0, 1.0);
}

SClassCabin::SClassCabin(double sample_rate)
    : sample_rate_(std::max(8000.0, sample_rate)) {
    // Smooth ~12 ms parameter ramp prevents clicks when switching seats or toggling Time Alignment
    smooth_coeff_ = 1.0 - std::exp(-1.0 / (0.012 * sample_rate_));
    elev_lp_alpha_ = lp_alpha(3800.0);

    const double max_itd_samples = kMaxItdSec * sample_rate_;
    base_delay_ = std::ceil(0.5 * max_itd_samples) + 6.0;

    // Max cabin diagonal is ~2.7 m (~7.9 ms propagation delay); allocate 14 ms margin
    const std::size_t delay_len = static_cast<std::size_t>(
        std::ceil(base_delay_ + 0.014 * sample_rate_ + max_itd_samples)) + 16;

    for (auto& rt : speakers_) {
        rt.delay_buf.assign(delay_len, 0.0);
        rt.write_pos = 0;
    }

    // Shared LR4 / Butterworth crossover bands matching W223 speaker specs
    sub_hp_20_.set_highpass(sample_rate_, 20.0);
    sub_xo_80_.configure(sample_rate_, 80.0);
    bass_xo_l_200_.configure(sample_rate_, 200.0);
    bass_xo_r_200_.configure(sample_rate_, 200.0);
    bass_xo_m_200_.configure(sample_rate_, 200.0);
    mid_xo_l_3k_.configure(sample_rate_, 3000.0);
    mid_xo_r_3k_.configure(sample_rate_, 3000.0);
    mid_xo_m_3k_.configure(sample_rate_, 3000.0);
    woofer_hp_l_40_.set_highpass(sample_rate_, 40.0);
    woofer_hp_r_40_.set_highpass(sample_rate_, 40.0);
    hr_hp_l_250_.set_highpass(sample_rate_, 250.0);
    hr_hp_r_250_.set_highpass(sample_rate_, 250.0);
    amb_hp_l_300_.set_highpass(sample_rate_, 300.0);
    amb_hp_r_300_.set_highpass(sample_rate_, 300.0);

    // Decorrelated pre-delays for overhead ambient feed (14.5 ms L, 19.2 ms R)
    amb_delay_l_.assign(std::max<std::size_t>(1, static_cast<std::size_t>(std::lround(0.0145 * sample_rate_))), 0.0);
    amb_delay_r_.assign(std::max<std::size_t>(1, static_cast<std::size_t>(std::lround(0.0192 * sample_rate_))), 0.0);

    init_reflections();
    set_config(0, true);
    reset();
}

void SClassCabin::init_reflections() {
    // Dense glass/dash/roof bounces: 2-12 ms
    constexpr std::array<double, kNumCabinTaps> kDelaysMs = { 2.3, 3.8, 5.4, 7.1, 9.3, 11.6 };
    constexpr std::array<double, kNumCabinTaps> kGains    = { 0.24, 0.20, 0.17, 0.13, 0.10, 0.08 };
    constexpr std::array<double, kNumCabinTaps> kAzDeg    = { -58.0, 54.0, -76.0, 72.0, -34.0, 38.0 };
    constexpr std::array<double, kNumCabinTaps> kLpHz     = { 6800.0, 6200.0, 5600.0, 5000.0, 4500.0, 4000.0 };

    std::size_t max_er = 1;
    for (std::size_t i = 0; i < kNumCabinTaps; ++i) {
        const std::size_t d = std::max<std::size_t>(
            1, static_cast<std::size_t>(std::lround(kDelaysMs[i] * 0.001 * sample_rate_)));
        const double ang = (kAzDeg[i] * (kPi / 180.0) + kHalfPi) * 0.5;
        er_taps_[i] = { d, kGains[i], std::cos(ang), std::sin(ang), lp_alpha(kLpHz[i]), 0.0 };
        max_er = std::max(max_er, d);
    }
    er_buf_.assign(max_er + 4, 0.0);
    er_pos_ = 0;

    // Very short ~0.15 s cabin decay via 4-channel orthonormal Hadamard FDN
    constexpr std::array<double, kNumFdnLines> kFdnMs = { 13.7, 17.9, 23.3, 29.1 };
    constexpr double kRt60Sec = 0.15;
    for (std::size_t i = 0; i < kNumFdnLines; ++i) {
        const std::size_t len = next_prime(static_cast<std::size_t>(std::lround(kFdnMs[i] * 0.001 * sample_rate_)));
        const double d_sec = static_cast<double>(len) / sample_rate_;
        fdn_[i].buf.assign(len, 0.0);
        fdn_[i].pos = 0;
        fdn_[i].feedback = std::clamp(std::pow(10.0, -3.0 * d_sec / kRt60Sec), 0.0, 0.78);
        fdn_[i].damp_alpha = lp_alpha(3800.0 - static_cast<double>(i) * 250.0);
        fdn_[i].damp_state = 0.0;
    }
}

void SClassCabin::set_config(int seat_index, bool time_align) noexcept {
    const int clamped_seat = std::clamp(seat_index, 0, static_cast<int>(kNumSeats) - 1);
    if (targets_ready_ && clamped_seat == seat_index_ && time_align == time_align_) {
        return;
    }
    seat_index_ = clamped_seat;
    time_align_ = time_align;
    recompute_targets();
    targets_ready_ = true;
}

void SClassCabin::recompute_targets() noexcept {
    const SeatPos& seat = kSeats[seat_index_];

    // 1. Find maximum speaker-to-seat distance r_max for Time Alignment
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

    // 2. Compute per-speaker 3D binaural targets
    constexpr double kRefDist = 0.50;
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

        // Optional Time Alignment (Seat Focus) vs raw physical propagation delay
        const double prop_sec = time_align_
            ? ((r_max - r) / kSpeedOfSoundMps)
            : (r / kSpeedOfSoundMps);

        // Woodworth spherical-head ITD
        const double itd_sec = (kHeadRadiusMeters / kSpeedOfSoundMps) * (std::sin(lat) + lat);
        const double max_d = static_cast<double>(rt.delay_buf.size() - 4);
        rt.tgt_delay_l = std::clamp(base_delay_ + (prop_sec + 0.5 * itd_sec) * sample_rate_, 1.0, max_d);
        rt.tgt_delay_r = std::clamp(base_delay_ + (prop_sec - 0.5 * itd_sec) * sample_rate_, 1.0, max_d);

        // Equal-power ILD panning + gentle cabin distance attenuation
        const double pan_angle = (lat + kHalfPi) * 0.5;
        const double g_dist = std::pow(kRefDist / std::max(r, kRefDist), 0.55);
        const double g_total = g_dist * sp.trim;
        rt.tgt_gain_l = std::cos(pan_angle) * g_total;
        rt.tgt_gain_r = std::sin(pan_angle) * g_total;

        // Far-ear head shadow LP modulated by |sin(lat)|
        const double shadow = std::abs(std::sin(lat));
        const double fc_far = 18000.0 * std::pow(2000.0 / 18000.0, shadow);
        const double alpha_far = lp_alpha(fc_far);
        const double alpha_near = lp_alpha(20000.0);
        if (lat >= 0.0) {
            rt.tgt_shadow_l = alpha_far;
            rt.tgt_shadow_r = alpha_near;
        } else {
            rt.tgt_shadow_l = alpha_near;
            rt.tgt_shadow_r = alpha_far;
        }

        // Subtle rear pinna warmth when behind listener
        const double rear_amt = std::max(0.0, -std::cos(theta));
        rt.tgt_rear_alpha = lp_alpha(20000.0 * std::pow(7000.0 / 20000.0, rear_amt));

        // Elevation high-shelf tilt driven by sin(elev_phi):
        //   positive (overhead) -> slight air lift (+0.32 max)
        //   negative (floor woofers/sub) -> slight high softening (-0.22 max)
        const double s_elev = std::sin(elev_phi);
        rt.tgt_elev_tilt = (s_elev >= 0.0) ? (0.32 * s_elev) : (0.22 * s_elev);
    }
}

void SClassCabin::reset() noexcept {
    sub_hp_20_.reset();
    sub_xo_80_.reset();
    bass_xo_l_200_.reset();
    bass_xo_r_200_.reset();
    bass_xo_m_200_.reset();
    mid_xo_l_3k_.reset();
    mid_xo_r_3k_.reset();
    mid_xo_m_3k_.reset();
    woofer_hp_l_40_.reset();
    woofer_hp_r_40_.reset();
    hr_hp_l_250_.reset();
    hr_hp_r_250_.reset();
    amb_hp_l_300_.reset();
    amb_hp_r_300_.reset();

    std::fill(amb_delay_l_.begin(), amb_delay_l_.end(), 0.0);
    std::fill(amb_delay_r_.begin(), amb_delay_r_.end(), 0.0);
    amb_pos_l_ = 0;
    amb_pos_r_ = 0;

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
}

double SClassCabin::read_hermite(const std::vector<double>& buf, std::size_t write_pos, double delay) noexcept {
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

StereoFrame SClassCabin::process_speaker(double input, SpeakerRuntime& rt) noexcept {
    const double k = smooth_coeff_;
    rt.delay_l    += k * (rt.tgt_delay_l    - rt.delay_l);
    rt.delay_r    += k * (rt.tgt_delay_r    - rt.delay_r);
    rt.gain_l     += k * (rt.tgt_gain_l     - rt.gain_l);
    rt.gain_r     += k * (rt.tgt_gain_r     - rt.gain_r);
    rt.shadow_l   += k * (rt.tgt_shadow_l   - rt.shadow_l);
    rt.shadow_r   += k * (rt.tgt_shadow_r   - rt.shadow_r);
    rt.rear_alpha += k * (rt.tgt_rear_alpha - rt.rear_alpha);
    rt.elev_tilt  += k * (rt.tgt_elev_tilt  - rt.elev_tilt);

    // Subtle elevation high-shelf tilt (driven by sin(phi))
    rt.lp_elev += elev_lp_alpha_ * (input - rt.lp_elev);
    const double tilted = input + rt.elev_tilt * (input - rt.lp_elev);

    // Rear warmth 1-pole LP
    rt.lp_rear += rt.rear_alpha * (tilted - rt.lp_rear);

    // Fractional ITD + propagation delay line
    rt.delay_buf[rt.write_pos] = rt.lp_rear;
    const double raw_l = read_hermite(rt.delay_buf, rt.write_pos, rt.delay_l);
    const double raw_r = read_hermite(rt.delay_buf, rt.write_pos, rt.delay_r);
    if (++rt.write_pos == rt.delay_buf.size()) rt.write_pos = 0;

    // Far-ear head shadow + equal-power ILD
    rt.lp_shadow_l += rt.shadow_l * (raw_l - rt.lp_shadow_l);
    rt.lp_shadow_r += rt.shadow_r * (raw_r - rt.lp_shadow_r);

    return {
        rt.lp_shadow_l * rt.gain_l,
        rt.lp_shadow_r * rt.gain_r
    };
}

StereoFrame SClassCabin::process_cabin_reflections(double mono_in, double diff_in) noexcept {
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

    // 4-channel orthonormal Hadamard FDN (very short ~0.15 s cabin decay)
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
        er_l * 0.16 + rev_l * 0.06,
        er_r * 0.16 + rev_r * 0.06
    };
}

StereoFrame SClassCabin::process_frame(double left, double right) noexcept {
    // 1. Derive Mid & decorrelated delayed Ambient feeds
    const double mid = 0.5 * (left + right);
    const double diff = 0.5 * (left - right);

    // 2. Shared LR4 frequency-band splits
    double sub_raw = 0.0, sub_unused = 0.0;
    sub_xo_80_.split(sub_hp_20_.process(mid), sub_raw, sub_unused);

    double low_l = 0.0, hi_l_200 = 0.0;
    double low_r = 0.0, hi_r_200 = 0.0;
    double low_m = 0.0, hi_m_200 = 0.0;
    bass_xo_l_200_.split(left, low_l, hi_l_200);
    bass_xo_r_200_.split(right, low_r, hi_r_200);
    bass_xo_m_200_.split(mid, low_m, hi_m_200);
    (void)low_m;

    const double woof_l = woofer_hp_l_40_.process(low_l);
    const double woof_r = woofer_hp_r_40_.process(low_r);

    double mid_l = 0.0, tw_l = 0.0;
    double mid_r = 0.0, tw_r = 0.0;
    double mid_m = 0.0, tw_m = 0.0;
    mid_xo_l_3k_.split(hi_l_200, mid_l, tw_l);
    mid_xo_r_3k_.split(hi_r_200, mid_r, tw_r);
    mid_xo_m_3k_.split(hi_m_200, mid_m, tw_m);

    const double hr_l = hr_hp_l_250_.process(left);
    const double hr_r = hr_hp_r_250_.process(right);

    // Delayed decorrelated ambient feed for 3D overhead drivers
    const double del_amb_l = amb_delay_l_[amb_pos_l_];
    const double del_amb_r = amb_delay_r_[amb_pos_r_];
    amb_delay_l_[amb_pos_l_] = amb_hp_l_300_.process(mid + 0.55 * diff);
    amb_delay_r_[amb_pos_r_] = amb_hp_r_300_.process(mid - 0.55 * diff);
    if (++amb_pos_l_ == amb_delay_l_.size()) amb_pos_l_ = 0;
    if (++amb_pos_r_ == amb_delay_r_.size()) amb_pos_r_ = 0;

    // 3. Route each band into its matching 3D W223 driver and sum binaurally
    double out_l = 0.0;
    double out_r = 0.0;
    auto mix = [&](std::size_t idx, double sig) noexcept {
        const StereoFrame f = process_speaker(sig, speakers_[idx]);
        out_l += f.left;
        out_r += f.right;
    };

    // Sub & Frontbass
    mix(0, sub_raw);
    mix(1, woof_l);
    mix(2, woof_r);

    // Midrange
    mix(3, mid_m);
    mix(4, mid_l);
    mix(5, mid_r);
    mix(6, mid_l);
    mix(7, mid_r);
    mix(8, mid_l);
    mix(9, mid_r);

    // Tweeters
    mix(10, tw_m);
    mix(11, tw_l);
    mix(12, tw_r);
    mix(13, tw_l);
    mix(14, tw_r);
    mix(15, tw_l);
    mix(16, tw_r);

    // 3D Overhead (delayed ambient feed -> zero vertical comb filtering)
    mix(17, del_amb_l);
    mix(18, del_amb_r);
    mix(19, del_amb_l);
    mix(20, del_amb_r);

    // Near-Ear Headrest
    mix(21, hr_l);
    mix(22, hr_r);
    mix(23, hr_l);
    mix(24, hr_r);

    // 4. Short glass/dash cabin reflections + master cabin loudness calibration
    const StereoFrame wet = process_cabin_reflections(mid, diff);
    constexpr double kCabinMasterTrim = 1.15;

    return {
        out_l * kCabinMasterTrim + wet.left,
        out_r * kCabinMasterTrim + wet.right
    };
}
