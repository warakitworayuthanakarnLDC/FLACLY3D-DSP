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

// --- Thread-Safe Plugin State ---
static std::unique_ptr<StereoEngine> g_engine;
static int g_current_srate = 0;
static int g_current_bps = 0;
static std::atomic<double> g_width_percent{25.0};
static HWND g_config_hwnd = nullptr;
static HWND g_slider_hwnd = nullptr;
static HWND g_label_hwnd  = nullptr;

// Fast, transparent peak-tracking gain reducer (zero pumping, zero clipping)
static double g_env = 1.0;

static inline StereoFrame transparent_limit_stereo(double left, double right, double sample_rate) {
    const double peak = std::max(std::abs(left), std::abs(right));
    constexpr double ceiling = 0.985; // Just under 0 dBFS

    // Instant attack if peak exceeds ceiling, smooth ~150 ms release
    const double release_coeff = std::exp(-1.0 / (0.150 * sample_rate));
    const double target_gain = (peak > ceiling) ? (ceiling / peak) : 1.0;

    if (target_gain < g_env) {
        g_env = target_gain; // Instant catch — zero hard clipping
    } else {
        g_env = g_env * release_coeff + target_gain * (1.0 - release_coeff);
    }

    return { left * g_env, right * g_env };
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
    return 1.0 + p * 2.0; // 0% -> 1.0x, 25% -> 1.5x (+3.5 dB), 100% -> 3.0x (+9.5 dB)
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
    g_engine = std::make_unique<StereoEngine>(44100.0, 0.0, 120.0, 511, 24);
    g_current_srate = 44100;
    g_current_bps = 24;
    g_env = 1.0;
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

// Helper: process one normalized f64 stereo pair with extra width range
static inline StereoFrame process_pair(double l, double r, double extra_side_boost) {
    const StereoFrame out = g_engine->process_frame_f64(l, r);

    const double inv_sqrt2 = 0.7071067811865475244;
    const double mid  = (out.left + out.right) * inv_sqrt2;
    const double side = (out.left - out.right) * inv_sqrt2 * extra_side_boost;

    return {
        (mid + side) * inv_sqrt2,
        (mid - side) * inv_sqrt2
    };
}

static int ModifySamples(winampDSPModule* this_mod, short int* samples, int numsamples, int bps, int nch, int srate) {
    (void)this_mod;
    if (!samples || numsamples <= 0 || nch != 2) {
        return numsamples;
    }

    if (!g_engine || srate != g_current_srate || bps != g_current_bps) {
        const int safe_bps = (bps == 16 || bps == 24) ? bps : 24;
        g_engine = std::make_unique<StereoEngine>(
            static_cast<double>(srate), 0.0, 120.0, 511, safe_bps
        );
        g_current_srate = srate;
        g_current_bps = bps;
        g_env = 1.0;
    }

    g_engine->set_width_percent(0.0);
    const double side_boost = calc_side_gain(g_width_percent.load());
    const double sr = static_cast<double>(srate);

    // -3.0 dB internal breathing room before transparent peak limiting
    constexpr double kInputHeadroom = 0.7079457843841379; // 10^(-3.0 / 20)

    if (bps == 16) {
        constexpr double kNorm16 = 1.0 / 32768.0;
        for (int i = 0; i < numsamples; ++i) {
            const double l = static_cast<double>(samples[i * 2]) * kNorm16 * kInputHeadroom;
            const double r = static_cast<double>(samples[i * 2 + 1]) * kNorm16 * kInputHeadroom;
            const StereoFrame widened = process_pair(l, r, side_boost);
            const StereoFrame limited = transparent_limit_stereo(widened.left, widened.right, sr);
            samples[i * 2]     = static_cast<short int>(std::lround(std::clamp(limited.left, -1.0, 1.0) * 32767.0));
            samples[i * 2 + 1] = static_cast<short int>(std::lround(std::clamp(limited.right, -1.0, 1.0) * 32767.0));
        }
    } else if (bps == 24) {
        constexpr double kNorm24 = 1.0 / 8388608.0;
        auto* bytes = reinterpret_cast<std::uint8_t*>(samples);
        for (int i = 0; i < numsamples; ++i) {
            std::uint8_t* frame = bytes + (i * 6);
            const double l = static_cast<double>(read_int24(frame)) * kNorm24 * kInputHeadroom;
            const double r = static_cast<double>(read_int24(frame + 3)) * kNorm24 * kInputHeadroom;
            const StereoFrame widened = process_pair(l, r, side_boost);
            const StereoFrame limited = transparent_limit_stereo(widened.left, widened.right, sr);
            write_int24(frame,     static_cast<std::int32_t>(std::lround(std::clamp(limited.left, -1.0, 1.0) * 8388607.0)));
            write_int24(frame + 3, static_cast<std::int32_t>(std::lround(std::clamp(limited.right, -1.0, 1.0) * 8388607.0)));
        }
    } else if (bps == 32) {
        constexpr double kNorm32 = 1.0 / 2147483648.0;
        auto* ibuf = reinterpret_cast<std::int32_t*>(samples);
        for (int i = 0; i < numsamples; ++i) {
            const double l = static_cast<double>(ibuf[i * 2]) * kNorm32 * kInputHeadroom;
            const double r = static_cast<double>(ibuf[i * 2 + 1]) * kNorm32 * kInputHeadroom;
            const StereoFrame widened = process_pair(l, r, side_boost);
            const StereoFrame limited = transparent_limit_stereo(widened.left, widened.right, sr);
            ibuf[i * 2]     = static_cast<std::int32_t>(std::llround(std::clamp(limited.left, -1.0, 1.0) * 2147483647.0));
            ibuf[i * 2 + 1] = static_cast<std::int32_t>(std::llround(std::clamp(limited.right, -1.0, 1.0) * 2147483647.0));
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