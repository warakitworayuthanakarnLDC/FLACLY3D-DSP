#include "binaural_panner.h"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace {
constexpr double kPi = std::numbers::pi;
constexpr double kHalfPi = 0.5 * std::numbers::pi;
constexpr double kTwoPi = 2.0 * std::numbers::pi;
constexpr double kHeadphoneStereoTrim = 0.7071067811865475244; // 1 / sqrt(2)

inline double wrap_pi(double angle) noexcept {
    while (angle > kPi) angle -= kTwoPi;
    while (angle < -kPi) angle += kTwoPi;
    return angle;
}
} // namespace

BinauralPanner::BinauralPanner(double sample_rate)
    : sample_rate_(std::max(8000.0, sample_rate)) {
    // ~12 ms parameter smoothing constant eliminates zipper noise during live dragging
    smooth_coeff_ = 1.0 - std::exp(-1.0 / (0.012 * sample_rate_));

    const double max_itd_samples = kMaxItdSec * sample_rate_;
    // Margin of 6 samples keeps Hermite 4-point stencil safely inside buffer bounds
    base_delay_ = std::ceil(0.5 * max_itd_samples) + 6.0;
    base_delay_samples_ = static_cast<std::size_t>(std::lround(base_delay_));

    const std::size_t buf_len = static_cast<std::size_t>(std::ceil(base_delay_ + 0.5 * max_itd_samples)) + 16;
    st_l_.delay_buf.assign(buf_len, 0.0);
    st_r_.delay_buf.assign(buf_len, 0.0);

    SpatialParams defaults{};
    set_params(defaults);
    reset();
}

double BinauralPanner::compute_distance(double lis_x, double lis_y, double src_x, double src_y) noexcept {
    const double dx = src_x - lis_x;
    const double dy = src_y - lis_y;
    return std::hypot(dx, dy);
}

double BinauralPanner::compute_azimuth_rad(double lis_x, double lis_y, double src_x, double src_y) noexcept {
    const double dx = src_x - lis_x;
    const double dy = src_y - lis_y;
    if (std::abs(dx) < 1e-12 && std::abs(dy) < 1e-12) {
        return 0.0;
    }
    // 0 = straight ahead (+y), +pi/2 = hard right (+x), -pi/2 = hard left (-x)
    return std::atan2(dx, dy);
}

double BinauralPanner::fold_front_back_rad(double azimuth_rad) noexcept {
    double phi = wrap_pi(azimuth_rad);
    if (phi > kHalfPi) {
        phi = kPi - phi;
    } else if (phi < -kHalfPi) {
        phi = -kPi - phi;
    }
    return phi;
}

double BinauralPanner::compute_itd_sec(double azimuth_rad) noexcept {
    const double phi = fold_front_back_rad(azimuth_rad);
    return (kHeadRadiusMeters / kSpeedOfSoundMps) * (std::sin(phi) + phi);
}

double BinauralPanner::lp_alpha(double cutoff_hz) const noexcept {
    const double fc = std::clamp(cutoff_hz, 20.0, 0.46 * sample_rate_);
    return std::clamp(1.0 - std::exp(-kTwoPi * fc / sample_rate_), 0.0, 1.0);
}

BinauralPanner::SpeakerTarget BinauralPanner::compute_speaker_target(
    double azimuth_rad, double distance_m, double ref_dist_m) const noexcept {
    SpeakerTarget tgt{};

    const double th = wrap_pi(azimuth_rad);
    const double phi = fold_front_back_rad(th);

    // 1. Woodworth spherical-head ITD, applied symmetrically around base_delay_
    const double itd_samples = (kHeadRadiusMeters / kSpeedOfSoundMps) * (std::sin(phi) + phi) * sample_rate_;
    tgt.delay_l = base_delay_ + 0.5 * itd_samples;
    tgt.delay_r = base_delay_ - 0.5 * itd_samples;

    // 2. Equal-power ILD panning (exact formula from spec on front-back folded phi)
    const double pan_angle = (phi + kHalfPi) * 0.5;
    tgt.gain_l = std::cos(pan_angle);
    tgt.gain_r = std::sin(pan_angle);

    // 3. Inverse-distance attenuation clamped at ref_dist_m
    const double r_ref = std::max(0.1, ref_dist_m);
    const double r = std::max(distance_m, r_ref);
    tgt.dist_gain = r_ref / r;

    // 4. Air absorption LP + subtle rear pinna warmth LP
    const double excess_r = std::max(0.0, distance_m - r_ref);
    const double fc_air = std::max(3200.0, 20000.0 * std::exp(-0.055 * excess_r));
    const double rear_amt = std::max(0.0, -std::cos(th));
    const double fc_rear = 20000.0 * std::pow(6500.0 / 20000.0, rear_amt);
    tgt.alpha_pre = lp_alpha(std::min(fc_air, fc_rear));

    // 5. Head-shadow 1-pole LP on the far ear, modulated by |sin(phi)|
    const double shadow = std::abs(std::sin(phi));
    const double fc_far = 18000.0 * std::pow(1800.0 / 18000.0, shadow);
    const double fc_near = 20000.0;
    if (phi >= 0.0) {
        // Source to the right -> Left ear is shadowed
        tgt.alpha_l = lp_alpha(fc_far);
        tgt.alpha_r = lp_alpha(fc_near);
    } else {
        // Source to the left -> Right ear is shadowed
        tgt.alpha_l = lp_alpha(fc_near);
        tgt.alpha_r = lp_alpha(fc_far);
    }

    return tgt;
}

void BinauralPanner::set_params(const SpatialParams& params) noexcept {
    const double dist = compute_distance(params.listener_x, params.listener_y, params.source_x, params.source_y);
    const double az = compute_azimuth_rad(params.listener_x, params.listener_y, params.source_x, params.source_y);
    const double spread_rad = std::clamp(params.speaker_spread_deg, 0.0, 80.0) * (kPi / 180.0);

    tgt_l_ = compute_speaker_target(az - spread_rad, dist, params.ref_distance);
    tgt_r_ = compute_speaker_target(az + spread_rad, dist, params.ref_distance);

    if (!initialized_) {
        initialized_ = true;
        auto snap = [](SpeakerState& st, const SpeakerTarget& tgt) noexcept {
            st.delay_l = tgt.delay_l;
            st.delay_r = tgt.delay_r;
            st.gain_l = tgt.gain_l;
            st.gain_r = tgt.gain_r;
            st.dist_gain = tgt.dist_gain;
            st.alpha_pre = tgt.alpha_pre;
            st.alpha_l = tgt.alpha_l;
            st.alpha_r = tgt.alpha_r;
        };
        snap(st_l_, tgt_l_);
        snap(st_r_, tgt_r_);
    }
}

void BinauralPanner::reset() noexcept {
    auto clear_state = [](SpeakerState& st, const SpeakerTarget& tgt) noexcept {
        std::fill(st.delay_buf.begin(), st.delay_buf.end(), 0.0);
        st.write_pos = 0;
        st.lp_pre = 0.0;
        st.lp_l = 0.0;
        st.lp_r = 0.0;
        st.delay_l = tgt.delay_l;
        st.delay_r = tgt.delay_r;
        st.gain_l = tgt.gain_l;
        st.gain_r = tgt.gain_r;
        st.dist_gain = tgt.dist_gain;
        st.alpha_pre = tgt.alpha_pre;
        st.alpha_l = tgt.alpha_l;
        st.alpha_r = tgt.alpha_r;
    };
    clear_state(st_l_, tgt_l_);
    clear_state(st_r_, tgt_r_);
    initialized_ = true;
}

double BinauralPanner::read_hermite(const std::vector<double>& buf, std::size_t write_pos, double delay) noexcept {
    const std::size_t size = buf.size();
    const double max_d = static_cast<double>(size - 4);
    const double clamped = std::clamp(delay, 1.0, max_d);
    const std::size_t idx = static_cast<std::size_t>(clamped);
    const double frac = clamped - static_cast<double>(idx);

    auto at = [&](std::size_t offset) noexcept -> double {
        const std::size_t pos = (write_pos + size - (offset % size)) % size;
        return buf[pos];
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

StereoFrame BinauralPanner::process_speaker(double input, SpeakerState& st, const SpeakerTarget& tgt) noexcept {
    // Smooth all parameters per sample to eliminate zipper noise / clicks on drag
    const double k = smooth_coeff_;
    st.delay_l   += k * (tgt.delay_l   - st.delay_l);
    st.delay_r   += k * (tgt.delay_r   - st.delay_r);
    st.gain_l    += k * (tgt.gain_l    - st.gain_l);
    st.gain_r    += k * (tgt.gain_r    - st.gain_r);
    st.dist_gain += k * (tgt.dist_gain - st.dist_gain);
    st.alpha_pre += k * (tgt.alpha_pre - st.alpha_pre);
    st.alpha_l   += k * (tgt.alpha_l   - st.alpha_l);
    st.alpha_r   += k * (tgt.alpha_r   - st.alpha_r);

    // Distance attenuation + air/rear absorption 1-pole LP
    const double attenuated = input * st.dist_gain;
    st.lp_pre += st.alpha_pre * (attenuated - st.lp_pre);

    // Write into pre-allocated circular delay line
    st.delay_buf[st.write_pos] = st.lp_pre;

    // Fractional Hermite read for Left and Right ears
    const double raw_l = read_hermite(st.delay_buf, st.write_pos, st.delay_l);
    const double raw_r = read_hermite(st.delay_buf, st.write_pos, st.delay_r);

    if (++st.write_pos == st.delay_buf.size()) {
        st.write_pos = 0;
    }

    // Far-ear head-shadow 1-pole LP + equal-power ILD gain
    st.lp_l += st.alpha_l * (raw_l - st.lp_l);
    st.lp_r += st.alpha_r * (raw_r - st.lp_r);

    return {
        st.lp_l * st.gain_l,
        st.lp_r * st.gain_r
    };
}

StereoFrame BinauralPanner::process_frame(double left, double right) noexcept {
    const StereoFrame from_l = process_speaker(left, st_l_, tgt_l_);
    const StereoFrame from_r = process_speaker(right, st_r_, tgt_r_);

    return {
        (from_l.left + from_r.left) * kHeadphoneStereoTrim,
        (from_l.right + from_r.right) * kHeadphoneStereoTrim
    };
}
