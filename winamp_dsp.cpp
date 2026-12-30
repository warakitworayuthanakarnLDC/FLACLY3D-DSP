#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>

#include <commctrl.h>

#pragma comment(lib, "comctl32.lib")
#pragma comment(lib, "user32.lib")

#include "stereo_engine.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <memory>
#include <vector>

// --- Winamp DSP v2 ABI Definitions ---
struct winampDSPModule {
    const char* description;
    HWND hwndParent;
    HINSTANCE hDllInstance;
    void (*Config)(winampDSPModule* this_mod);
    int  (*Init)(winampDSPModule* this_mod);
    int  (*ModifySamples)(winampDSPModule* this_mod, short int* samples, int numsamples, int bps, int nch, int srate);
    void (*Quit)(winampDSPModule* this_mod);
    void* userData;
};

struct winampDSPHeader {
    int version;
    const char* description;
    winampDSPModule* (*getModule)(int which);
};

// --- Allocation-Free Stereo-Linked Lookahead Peak Limiter ---
// Delays audio by L samples, tracks the sliding-window minimum required gain
// over [n - L, n] with a pre-allocated monotonic deque, then smooths gain with
// an exact L-sample boxcar attack ramp. Mathematically guarantees zero overshoot
// above ceiling, smooth ramp-down on rising bass crests, and exact unity bypass
// when all peaks in the window stay <= ceiling.
class LookaheadLimiter {
public:
    explicit LookaheadLimiter(double sample_rate = 44100.0,
                              double ceiling = 0.985,
                              double lookahead_sec = 0.005,
                              double release_sec = 0.150)
        : ceiling_(ceiling),
          lookahead_(std::max<std::size_t>(1, static_cast<std::size_t>(std::lround(sample_rate * lookahead_sec)))),
          release_coeff_(std::exp(-1.0 / std::max(1.0, sample_rate * release_sec))),
          delay_l_(lookahead_, 0.0),
          delay_r_(lookahead_, 0.0),
          dq_idx_(lookahead_ + 2, 0),
          dq_val_(lookahead_ + 2, 1.0),
          dq_cap_(lookahead_ + 2),
          box_buf_(lookahead_, 1.0),
          box_sum_(static_cast<double>(lookahead_)) {}

    void reset() noexcept {
        std::fill(delay_l_.begin(), delay_l_.end(), 0.0);
        std::fill(delay_r_.begin(), delay_r_.end(), 0.0);
        delay_pos_ = 0;

        dq_head_ = 0;
        dq_tail_ = 0;
        dq_size_ = 0;

        std::fill(box_buf_.begin(), box_buf_.end(), 1.0);
        box_pos_ = 0;
        box_sum_ = static_cast<double>(lookahead_);
        box_active_ = 0;

        g_env_ = 1.0;
        sample_idx_ = 0;
    }

    bool is_unity() const noexcept {
        return box_active_ == 0 && g_env_ >= 1.0 && dq_size_ == 0;
    }

    StereoFrame process(double left, double right, bool bypass) noexcept {
        // 1. Read delayed frame (delayed by exact lookahead_ samples) and push current frame
        const double delayed_l = delay_l_[delay_pos_];
        const double delayed_r = delay_r_[delay_pos_];
        delay_l_[delay_pos_] = left;
        delay_r_[delay_pos_] = right;
        if (++delay_pos_ == lookahead_) delay_pos_ = 0;

        // 2. Compute required attenuation for the incoming sample
        const double peak = std::max(std::abs(left), std::abs(right));
        const double req = (!bypass && peak > ceiling_) ? (ceiling_ / peak) : 1.0;

        // 3. Sliding-window minimum over [sample_idx_ - lookahead_, sample_idx_]
        // Pop expired indices from front
        while (dq_size_ > 0) {
            const std::uint64_t front_idx = dq_idx_[dq_head_];
            if (sample_idx_ > lookahead_ && front_idx < sample_idx_ - lookahead_) {
                if (++dq_head_ == dq_cap_) dq_head_ = 0;
                --dq_size_;
            } else {
                break;
            }
        }

        // Only store values strictly below 1.0; empty deque implies min == 1.0
        if (req < 1.0) {
            while (dq_size_ > 0) {
                const std::size_t back = (dq_tail_ == 0) ? (dq_cap_ - 1) : (dq_tail_ - 1);
                if (dq_val_[back] >= req) {
                    dq_tail_ = back;
                    --dq_size_;
                } else {
                    break;
                }
            }
            dq_idx_[dq_tail_] = sample_idx_;
            dq_val_[dq_tail_] = req;
            if (++dq_tail_ == dq_cap_) dq_tail_ = 0;
            ++dq_size_;
        }

        const double win_min = (dq_size_ > 0) ? dq_val_[dq_head_] : 1.0;
        ++sample_idx_;

        // 4. Instant lookahead hold + smooth exponential release
        if (win_min < g_env_) {
            g_env_ = win_min;
        } else {
            g_env_ = g_env_ * release_coeff_ + win_min * (1.0 - release_coeff_);
            if (win_min >= 1.0 && g_env_ > 0.9999995) {
                g_env_ = 1.0;
            }
        }

        // 5. Exact lookahead_-sample boxcar smoother -> smooth attack ramp, zero overshoot
        const double old_val = box_buf_[box_pos_];
        const double new_val = g_env_;
        if (old_val < 1.0) --box_active_;
        if (new_val < 1.0) ++box_active_;
        box_buf_[box_pos_] = new_val;
        if (++box_pos_ == lookahead_) box_pos_ = 0;

        if (box_active_ == 0) {
            box_sum_ = static_cast<double>(lookahead_);
            return { delayed_l, delayed_r };
        }

        box_sum_ += (new_val - old_val);
        double gain = box_sum_ / static_cast<double>(lookahead_);
        gain = std::clamp(gain, 0.0, 1.0);

        return { delayed_l * gain, delayed_r * gain };
    }

private:
    double ceiling_;
    std::size_t lookahead_;
    double release_coeff_;

    std::vector<double> delay_l_;
    std::vector<double> delay_r_;
    std::size_t delay_pos_{0};

    std::vector<std::uint64_t> dq_idx_;
    std::vector<double> dq_val_;
    std::size_t dq_cap_;
    std::size_t dq_head_{0};
    std::size_t dq_tail_{0};
    std::size_t dq_size_{0};

    std::vector<double> box_buf_;
    std::size_t box_pos_{0};
    double box_sum_;
    std::size_t box_active_{0};

    double g_env_{1.0};
    std::uint64_t sample_idx_{0};
};

// --- Thread-Safe Plugin State ---
static constexpr double kMaxSideGain = 3.0;
static constexpr double kCrossoverHz = 120.0;
static constexpr double kLimiterCeiling = 0.985; // Just under 0 dBFS

static std::unique_ptr<StereoEngine> g_engine;
static std::unique_ptr<LookaheadLimiter> g_limiter;
static std::unique_ptr<TpdfDither> g_dither_l;
static std::unique_ptr<TpdfDither> g_dither_r;
static int g_current_srate = 0;
static int g_current_bps = 0;
static std::atomic<double> g_width_percent{25.0};
static HWND g_config_hwnd = nullptr;
static HWND g_slider_hwnd = nullptr;
static HWND g_label_hwnd  = nullptr;

// Scale FIR tap count with sample rate (~46 ms kernel / ~23 ms group delay)
// so the 120 Hz bass-protection crossover stays tight across 44.1 / 48 / 96 / 192 kHz.
static std::size_t choose_fir_taps(double sample_rate) {
    const double sr = std::clamp(sample_rate, 8000.0, 384000.0);
    std::size_t taps = static_cast<std::size_t>(std::lround(sr * (2047.0 / 44100.0)));
    taps = std::clamp<std::size_t>(taps, 511, 8191);
    if (taps % 2 == 0) ++taps;
    return taps;
}

static void init_dsp(int srate, int bps) {
    const double sr = static_cast<double>(srate);
    const int safe_bps = (bps == 16 || bps == 24) ? bps : 24;
    const double width = g_width_percent.load(std::memory_order_relaxed);

    g_engine = std::make_unique<StereoEngine>(
        sr, width, kCrossoverHz, choose_fir_taps(sr), safe_bps, kMaxSideGain
    );
    g_limiter = std::make_unique<LookaheadLimiter>(sr, kLimiterCeiling, 0.005, 0.150);
    g_dither_l = std::make_unique<TpdfDither>(safe_bps, 0x9E3779B97F4A7C15ULL);
    g_dither_r = std::make_unique<TpdfDither>(safe_bps, 0xD1B54A32D192ED03ULL);
    g_current_srate = srate;
    g_current_bps = bps;
}

// Helper: unpack/pack 24-bit little-endian signed int
static inline std::int32_t read_int24(const std::uint8_t* p) {
    std::int32_t v = static_cast<std::int32_t>(p[0])
                   | (static_cast<std::int32_t>(p[1]) << 8)
                   | (static_cast<std::int32_t>(p[2]) << 16);
    if (v & 0x00800000) v |= 0xFF000000;
    return v;
}

static inline void write_int24(std::uint8_t* p, std::int32_t v) {
    p[0] = static_cast<std::uint8_t>(v & 0xFF);
    p[1] = static_cast<std::uint8_t>((v >> 8) & 0xFF);
    p[2] = static_cast<std::uint8_t>((v >> 16) & 0xFF);
}

// Map 0-100% slider to an unmistakable Side gain factor (k = 1.0 to 3.0)
static inline double calc_side_gain(double width_percent) {
    const double p = std::clamp(width_percent, 0.0, 100.0) / 100.0;
    return 1.0 + p * (kMaxSideGain - 1.0); // 0% -> 1.0x, 25% -> 1.5x (+3.5 dB), 100% -> 3.0x (+9.5 dB)
}

static void update_label(int pos) {
    if (!g_label_hwnd) return;
    const double k = calc_side_gain(static_cast<double>(pos));
    const double db = 20.0 * std::log10(k);
    char buf[128];
    std::snprintf(buf, sizeof(buf),
        "Width: %d%% (%.2fx / +%.2f dB)  |  Stream: %d Hz, %d-bit",
        pos, k, db, g_current_srate, g_current_bps);
    SetWindowTextA(g_label_hwnd, buf);
}

// --- Larger, Readable Win32 Slider Window ---
static LRESULT CALLBACK ConfigWndProc(HWND hwnd, UINT msg, WPARAM wParam, LPARAM lParam) {
    switch (msg) {
        case WM_CREATE: {
            const int init_val = static_cast<int>(std::lround(g_width_percent.load()));

            g_label_hwnd = CreateWindowA(
                "STATIC", "", WS_VISIBLE | WS_CHILD | SS_CENTER,
                20, 20, 400, 26, hwnd, nullptr, nullptr, nullptr
            );
            update_label(init_val);

            g_slider_hwnd = CreateWindowA(
                TRACKBAR_CLASSA, "",
                WS_VISIBLE | WS_CHILD | TBS_HORZ | TBS_AUTOTICKS,
                25, 58, 390, 42, hwnd, (HMENU)1001, nullptr, nullptr
            );
            SendMessageA(g_slider_hwnd, TBM_SETRANGE, TRUE, MAKELPARAM(0, 100));
            SendMessageA(g_slider_hwnd, TBM_SETTICFREQ, 10, 0);
            SendMessageA(g_slider_hwnd, TBM_SETPOS, TRUE, init_val);

            CreateWindowA("STATIC", "0% (Bypass)", WS_VISIBLE | WS_CHILD | SS_LEFT,
                          25, 102, 100, 20, hwnd, nullptr, nullptr, nullptr);
            CreateWindowA("STATIC", "50%", WS_VISIBLE | WS_CHILD | SS_CENTER,
                          170, 102, 100, 20, hwnd, nullptr, nullptr, nullptr);
            CreateWindowA("STATIC", "100% (Max)", WS_VISIBLE | WS_CHILD | SS_RIGHT,
                          315, 102, 100, 20, hwnd, nullptr, nullptr, nullptr);
            return 0;
        }
        case WM_HSCROLL: {
            if (reinterpret_cast<HWND>(lParam) == g_slider_hwnd) {
                const int pos = static_cast<int>(SendMessageA(g_slider_hwnd, TBM_GETPOS, 0, 0));
                g_width_percent.store(static_cast<double>(pos));
                update_label(pos);
            }
            return 0;
        }
        case WM_CLOSE:
            DestroyWindow(hwnd);
            g_config_hwnd = nullptr;
            g_slider_hwnd = nullptr;
            g_label_hwnd = nullptr;
            return 0;
    }
    return DefWindowProcA(hwnd, msg, wParam, lParam);
}

static int Init(winampDSPModule* this_mod) {
    (void)this_mod;
    init_dsp(44100, 24);
    return 0;
}

static void Config(winampDSPModule* this_mod) {
    if (g_config_hwnd && IsWindow(g_config_hwnd)) {
        SetForegroundWindow(g_config_hwnd);
        return;
    }

    INITCOMMONCONTROLSEX icex{ sizeof(INITCOMMONCONTROLSEX), ICC_BAR_CLASSES };
    InitCommonControlsEx(&icex);

    const char* class_name = "StereoF64ConfigWndV2";
    WNDCLASSA wc{};
    wc.lpfnWndProc = ConfigWndProc;
    wc.hInstance = this_mod->hDllInstance;
    wc.hbrBackground = reinterpret_cast<HBRUSH>(COLOR_WINDOW + 1);
    wc.lpszClassName = class_name;
    RegisterClassA(&wc);

    g_config_hwnd = CreateWindowA(
        class_name, "Stereo Enhancer f64 - Controls",
        WS_OVERLAPPED | WS_CAPTION | WS_SYSMENU | WS_VISIBLE,
        CW_USEDEFAULT, CW_USEDEFAULT, 460, 175,
        this_mod->hwndParent, nullptr, this_mod->hDllInstance, nullptr
    );
}

static int ModifySamples(winampDSPModule* this_mod, short int* samples, int numsamples, int bps, int nch, int srate) {
    (void)this_mod;
    if (!samples || numsamples <= 0 || nch != 2 || srate <= 0) {
        return numsamples;
    }

    if (!g_engine || !g_limiter || !g_dither_l || !g_dither_r ||
        srate != g_current_srate || bps != g_current_bps) {
        init_dsp(srate, bps);
    }

    const double width = std::clamp(g_width_percent.load(std::memory_order_relaxed), 0.0, 100.0);
    g_engine->set_width_percent(width);
    const bool bypass_limiter = (width <= 0.0);

    if (bps == 16) {
        constexpr double kNorm16 = 1.0 / 32768.0;
        for (int i = 0; i < numsamples; ++i) {
            const double l = static_cast<double>(samples[i * 2]) * kNorm16;
            const double r = static_cast<double>(samples[i * 2 + 1]) * kNorm16;
            const StereoFrame widened = g_engine->process_frame_f64(l, r);
            const bool exact_bypass = bypass_limiter && g_limiter->is_unity();
            const StereoFrame limited = g_limiter->process(widened.left, widened.right, bypass_limiter);
            if (exact_bypass && g_limiter->is_unity()) {
                samples[i * 2]     = static_cast<short int>(std::clamp(std::lround(limited.left * 32768.0), -32768L, 32767L));
                samples[i * 2 + 1] = static_cast<short int>(std::clamp(std::lround(limited.right * 32768.0), -32768L, 32767L));
            } else {
                samples[i * 2]     = static_cast<short int>(g_dither_l->quantize_sample(limited.left));
                samples[i * 2 + 1] = static_cast<short int>(g_dither_r->quantize_sample(limited.right));
            }
        }
    } else if (bps == 24) {
        constexpr double kNorm24 = 1.0 / 8388608.0;
        auto* bytes = reinterpret_cast<std::uint8_t*>(samples);
        for (int i = 0; i < numsamples; ++i) {
            std::uint8_t* frame = bytes + (i * 6);
            const double l = static_cast<double>(read_int24(frame)) * kNorm24;
            const double r = static_cast<double>(read_int24(frame + 3)) * kNorm24;
            const StereoFrame widened = g_engine->process_frame_f64(l, r);
            const bool exact_bypass = bypass_limiter && g_limiter->is_unity();
            const StereoFrame limited = g_limiter->process(widened.left, widened.right, bypass_limiter);
            if (exact_bypass && g_limiter->is_unity()) {
                write_int24(frame,     static_cast<std::int32_t>(std::clamp(std::llround(limited.left * 8388608.0), -8388608LL, 8388607LL)));
                write_int24(frame + 3, static_cast<std::int32_t>(std::clamp(std::llround(limited.right * 8388608.0), -8388608LL, 8388607LL)));
            } else {
                write_int24(frame,     g_dither_l->quantize_sample(limited.left));
                write_int24(frame + 3, g_dither_r->quantize_sample(limited.right));
            }
        }
    } else if (bps == 32) {
        constexpr double kNorm32 = 1.0 / 2147483648.0;
        auto* ibuf = reinterpret_cast<std::int32_t*>(samples);
        for (int i = 0; i < numsamples; ++i) {
            const double l = static_cast<double>(ibuf[i * 2]) * kNorm32;
            const double r = static_cast<double>(ibuf[i * 2 + 1]) * kNorm32;
            const StereoFrame widened = g_engine->process_frame_f64(l, r);
            const StereoFrame limited = g_limiter->process(widened.left, widened.right, bypass_limiter);
            ibuf[i * 2]     = static_cast<std::int32_t>(std::clamp(std::llround(limited.left * 2147483648.0), -2147483648LL, 2147483647LL));
            ibuf[i * 2 + 1] = static_cast<std::int32_t>(std::clamp(std::llround(limited.right * 2147483648.0), -2147483648LL, 2147483647LL));
        }
    }

    return numsamples;
}

static void Quit(winampDSPModule* this_mod) {
    (void)this_mod;
    if (g_config_hwnd && IsWindow(g_config_hwnd)) {
        DestroyWindow(g_config_hwnd);
        g_config_hwnd = nullptr;
    }
    g_engine.reset();
    g_limiter.reset();
    g_dither_l.reset();
    g_dither_r.reset();
}

static winampDSPModule g_module = {
    "Transparent Stereo Enhancer (f64)",
    nullptr,
    nullptr,
    Config,
    Init,
    ModifySamples,
    Quit,
    nullptr
};

static winampDSPModule* getModule(int which) {
    return (which == 0) ? &g_module : nullptr;
}

static winampDSPHeader g_header = {
    0x20,
    "Stereo Enhancer f64 DSP",
    getModule
};

extern "C" __declspec(dllexport) winampDSPHeader* winampDSPGetHeader2() {
    return &g_header;
}