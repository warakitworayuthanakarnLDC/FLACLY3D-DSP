#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>

#include <commctrl.h>

#pragma comment(lib, "comctl32.lib")
#pragma comment(lib, "user32.lib")
#pragma comment(lib, "gdi32.lib")

#include "binaural_panner.h"
#include "ferrari_458.h"
#include "room_reflections.h"
#include "sclass_cabin.h"
#include "tpdf_dither.h"
#include "yaris_cabin.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <memory>
#include <numbers>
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

    StereoFrame process(double left, double right) noexcept {
        const double delayed_l = delay_l_[delay_pos_];
        const double delayed_r = delay_r_[delay_pos_];
        delay_l_[delay_pos_] = left;
        delay_r_[delay_pos_] = right;
        if (++delay_pos_ == lookahead_) delay_pos_ = 0;

        const double peak = std::max(std::abs(left), std::abs(right));
        const double req = (peak > ceiling_) ? (ceiling_ / peak) : 1.0;

        while (dq_size_ > 0) {
            const std::uint64_t front_idx = dq_idx_[dq_head_];
            if (sample_idx_ > lookahead_ && front_idx < sample_idx_ - lookahead_) {
                if (++dq_head_ == dq_cap_) dq_head_ = 0;
                --dq_size_;
            } else {
                break;
            }
        }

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

        if (win_min < g_env_) {
            g_env_ = win_min;
        } else {
            g_env_ = g_env_ * release_coeff_ + win_min * (1.0 - release_coeff_);
            if (win_min >= 1.0 && g_env_ > 0.99999999) {
                g_env_ = 1.0;
            }
        }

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
        const double gain = std::clamp(box_sum_ / static_cast<double>(lookahead_), 0.0, 1.0);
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

// --- Modes & Stage Bounds ---
enum class PluginMode : int {
    Room    = 0,
    Concert = 1,
    SClass  = 2,
    Yaris   = 3,
    F458    = 4
};

struct StageBounds {
    double min_x, max_x, min_y, max_y;
    double grid_step, ring_step, ref_dist;
    double default_lis_x, default_lis_y, default_src_x, default_src_y;
};

static constexpr StageBounds kRoomBounds = {
    -3.5, 3.5, -3.0, 4.0, 1.0, 1.0, 1.2, 0.0, -0.6, 0.0, 0.6
};

static constexpr StageBounds kConcertBounds = {
    -10.0, 10.0, -6.0, 14.0, 2.0, 3.0, 3.0, 0.0, -1.0, 0.0, 3.0
};

static inline const StageBounds& get_stage_bounds(int mode) noexcept {
    return (mode == static_cast<int>(PluginMode::Concert)) ? kConcertBounds : kRoomBounds;
}

// --- Lock-Free Atomic Parameters (UI Thread <-> Audio Thread) ---
static constexpr double kSpeakerSpreadDeg = 35.0;
static constexpr double kLimiterCeiling   = 0.985;
static constexpr double kWetFeedTrim      = 0.7071067811865475244;

static std::atomic<int>    g_mode{static_cast<int>(PluginMode::SClass)};
static std::atomic<double> g_listener_x{kRoomBounds.default_lis_x};
static std::atomic<double> g_listener_y{kRoomBounds.default_lis_y};
static std::atomic<double> g_source_x{kRoomBounds.default_src_x};
static std::atomic<double> g_source_y{kRoomBounds.default_src_y};
static std::atomic<int>    g_sclass_seat{0};       // 0 = Driver (RHD)
static std::atomic<bool>   g_sclass_align{true};   // ON by default
static std::atomic<int>    g_yaris_seat{0};        // 0 = Driver (RHD)
static std::atomic<bool>   g_yaris_align{false};   // OFF by default
static std::atomic<bool>   g_yaris_rear_deck{false}; // Hatchback by default
static std::atomic<int>    g_458_seat{0};          // 0 = Driver (RHD)
static std::atomic<bool>   g_458_align{true};      // ON by default
static std::atomic<bool>   g_458_top_down{false};  // Top Up by default
static std::atomic<int>    g_current_srate{44100};
static std::atomic<int>    g_current_bps{24};

// --- Audio Thread Engine State ---
static std::unique_ptr<BinauralPanner>   g_panner;
static std::unique_ptr<RoomReflections>  g_reflections;
static std::unique_ptr<SClassCabin>      g_sclass;
static std::unique_ptr<YarisCabin>       g_yaris;
static std::unique_ptr<Ferrari458Cabin>  g_f458;
static std::unique_ptr<LookaheadLimiter> g_limiter;
static std::unique_ptr<TpdfDither>       g_dither_l;
static std::unique_ptr<TpdfDither>       g_dither_r;

// Smooth 25 ms crossfade weights for switching engines without clicks
static double g_mix_sclass = 1.0;
static double g_mix_yaris  = 0.0;
static double g_mix_f458   = 0.0;
static double g_mix_step   = 0.001;
static int g_engine_srate  = 0;
static int g_engine_bps    = 0;

// --- UI Control IDs & Handles ---
static constexpr int kIdRadioRoom      = 2001;
static constexpr int kIdRadioConcert   = 2002;
static constexpr int kIdRadioSClass    = 2003;
static constexpr int kIdRadioYaris     = 2004;
static constexpr int kIdRadioF458      = 2005;
static constexpr int kIdBtnReset       = 2006;
static constexpr int kIdChkSClassAlign = 2007;
static constexpr int kIdChkYarisAlign  = 2008;
static constexpr int kIdChkYarisDeck   = 2009;
static constexpr int kIdChk458Align    = 2010;
static constexpr int kIdBtn458Roof     = 2011;
static constexpr UINT_PTR kTimerId     = 3001;

static HWND  g_config_hwnd     = nullptr;
static HWND  g_canvas_hwnd     = nullptr;
static HWND  g_radio_room      = nullptr;
static HWND  g_radio_hall      = nullptr;
static HWND  g_radio_sclass    = nullptr;
static HWND  g_radio_yaris     = nullptr;
static HWND  g_radio_f458      = nullptr;
static HWND  g_btn_reset       = nullptr;
static HWND  g_chk_sclass_al   = nullptr;
static HWND  g_chk_yaris_al    = nullptr;
static HWND  g_chk_yaris_deck  = nullptr;
static HWND  g_chk_458_al      = nullptr;
static HWND  g_btn_458_roof    = nullptr;
static HWND  g_readout_1       = nullptr;
static HWND  g_readout_2       = nullptr;
static HFONT g_ui_font         = nullptr;
static HFONT g_bold_font       = nullptr;

enum class DragTarget { None, Source, Listener };
static DragTarget g_drag = DragTarget::None;

// --- 24-bit PCM Helpers ---
static inline std::int32_t read_int24(const std::uint8_t* p) noexcept {
    std::int32_t v = static_cast<std::int32_t>(p[0])
                   | (static_cast<std::int32_t>(p[1]) << 8)
                   | (static_cast<std::int32_t>(p[2]) << 16);
    if (v & 0x00800000) v |= static_cast<std::int32_t>(0xFF000000u);
    return v;
}

static inline void write_int24(std::uint8_t* p, std::int32_t v) noexcept {
    p[0] = static_cast<std::uint8_t>(v & 0xFF);
    p[1] = static_cast<std::uint8_t>((v >> 8) & 0xFF);
    p[2] = static_cast<std::uint8_t>((v >> 16) & 0xFF);
}

static void init_dsp(int srate, int bps) {
    const double sr = static_cast<double>(std::max(8000, srate));
    const int safe_bps = (bps == 16 || bps == 24) ? bps : 24;

    g_panner      = std::make_unique<BinauralPanner>(sr);
    g_reflections = std::make_unique<RoomReflections>(sr);
    g_sclass      = std::make_unique<SClassCabin>(sr);
    g_yaris       = std::make_unique<YarisCabin>(sr);
    g_f458        = std::make_unique<Ferrari458Cabin>(sr);
    g_limiter     = std::make_unique<LookaheadLimiter>(sr, kLimiterCeiling, 0.005, 0.150);
    g_dither_l    = std::make_unique<TpdfDither>(safe_bps, 0x9E3779B97F4A7C15ULL);
    g_dither_r    = std::make_unique<TpdfDither>(safe_bps, 0xD1B54A32D192ED03ULL);

    g_mix_step = 1.0 / std::max(1.0, 0.025 * sr);

    const int mode_int = g_mode.load(std::memory_order_relaxed);
    g_mix_sclass = (mode_int == static_cast<int>(PluginMode::SClass)) ? 1.0 : 0.0;
    g_mix_yaris  = (mode_int == static_cast<int>(PluginMode::Yaris))  ? 1.0 : 0.0;
    g_mix_f458   = (mode_int == static_cast<int>(PluginMode::F458))   ? 1.0 : 0.0;

    const AcousticMode ac_mode = (mode_int == static_cast<int>(PluginMode::Concert))
        ? AcousticMode::Concert : AcousticMode::Room;
    g_reflections->set_mode(ac_mode);
    g_reflections->reset();

    const StageBounds& b = get_stage_bounds(mode_int);
    g_panner->set_params({
        g_listener_x.load(std::memory_order_relaxed),
        g_listener_y.load(std::memory_order_relaxed),
        g_source_x.load(std::memory_order_relaxed),
        g_source_y.load(std::memory_order_relaxed),
        b.ref_dist,
        kSpeakerSpreadDeg
    });
    g_panner->reset();

    g_sclass->set_config(
        g_sclass_seat.load(std::memory_order_relaxed),
        g_sclass_align.load(std::memory_order_relaxed));
    g_sclass->reset();

    g_yaris->set_config(
        g_yaris_seat.load(std::memory_order_relaxed),
        g_yaris_align.load(std::memory_order_relaxed),
        g_yaris_rear_deck.load(std::memory_order_relaxed));
    g_yaris->reset();

    g_f458->set_config(
        g_458_seat.load(std::memory_order_relaxed),
        g_458_align.load(std::memory_order_relaxed),
        g_458_top_down.load(std::memory_order_relaxed));
    g_f458->reset();

    g_engine_srate = srate;
    g_engine_bps   = bps;
    g_current_srate.store(srate, std::memory_order_relaxed);
    g_current_bps.store(bps, std::memory_order_relaxed);
}

static void apply_stage_defaults(int mode) noexcept {
    if (mode == static_cast<int>(PluginMode::Room) || mode == static_cast<int>(PluginMode::Concert)) {
        const StageBounds& b = get_stage_bounds(mode);
        g_listener_x.store(b.default_lis_x, std::memory_order_relaxed);
        g_listener_y.store(b.default_lis_y, std::memory_order_relaxed);
        g_source_x.store(b.default_src_x, std::memory_order_relaxed);
        g_source_y.store(b.default_src_y, std::memory_order_relaxed);
    }
}

static void sync_mode_controls() {
    const int mode = g_mode.load(std::memory_order_relaxed);
    const bool is_stage  = (mode == static_cast<int>(PluginMode::Room) || mode == static_cast<int>(PluginMode::Concert));
    const bool is_sclass = (mode == static_cast<int>(PluginMode::SClass));
    const bool is_yaris  = (mode == static_cast<int>(PluginMode::Yaris));
    const bool is_458    = (mode == static_cast<int>(PluginMode::F458));

    if (g_btn_reset)      ShowWindow(g_btn_reset,      is_stage  ? SW_SHOW : SW_HIDE);
    if (g_chk_sclass_al)  ShowWindow(g_chk_sclass_al,  is_sclass ? SW_SHOW : SW_HIDE);
    if (g_chk_yaris_al)   ShowWindow(g_chk_yaris_al,   is_yaris  ? SW_SHOW : SW_HIDE);
    if (g_chk_yaris_deck) ShowWindow(g_chk_yaris_deck, is_yaris  ? SW_SHOW : SW_HIDE);
    if (g_chk_458_al)     ShowWindow(g_chk_458_al,     is_458    ? SW_SHOW : SW_HIDE);
    if (g_btn_458_roof) {
        ShowWindow(g_btn_458_roof, is_458 ? SW_SHOW : SW_HIDE);
        SetWindowTextA(g_btn_458_roof,
            g_458_top_down.load(std::memory_order_relaxed) ? "Roof: TOP DOWN (Open Air)" : "Roof: TOP UP (Hardtop)");
    }
}

static void update_readout() {
    if (!g_readout_1 || !g_readout_2) return;
    const int mode = g_mode.load(std::memory_order_relaxed);
    const int sr   = g_current_srate.load(std::memory_order_relaxed);
    const int bps  = g_current_bps.load(std::memory_order_relaxed);

    char line1[192];
    char line2[192];
    if (mode == static_cast<int>(PluginMode::SClass)) {
        const int seat = std::clamp(g_sclass_seat.load(std::memory_order_relaxed),
                                    0, static_cast<int>(SClassCabin::kNumSeats) - 1);
        const bool align = g_sclass_align.load(std::memory_order_relaxed);
        std::snprintf(line1, sizeof(line1),
            "Mode: W223 S-Class (RHD)   |   Seat: %s",
            SClassCabin::kSeats[seat].name);
        std::snprintf(line2, sizeof(line2),
            "Focus: %s   |   Stream: %d Hz, %d-bit   |   25 Drivers (3D f64)",
            align ? "Time-Aligned" : "Physical Delay", sr, bps);
    } else if (mode == static_cast<int>(PluginMode::F458)) {
        const int seat = std::clamp(g_458_seat.load(std::memory_order_relaxed),
                                    0, static_cast<int>(Ferrari458Cabin::kNumSeats) - 1);
        const bool align    = g_458_align.load(std::memory_order_relaxed);
        const bool top_down = g_458_top_down.load(std::memory_order_relaxed);
        std::snprintf(line1, sizeof(line1),
            "Mode: Ferrari 458 Spider RHD   |   Seat: %s   |   %s",
            Ferrari458Cabin::kSeats[seat].name,
            top_down ? "TOP DOWN" : "TOP UP");
        std::snprintf(line2, sizeof(line2),
            "Focus: %s   |   Stream: %d Hz, %d-bit   |   11-Spk JBL (640W f64)",
            align ? "Time-Aligned" : "Physical Delay", sr, bps);
    } else if (mode == static_cast<int>(PluginMode::Yaris)) {
        const int seat = std::clamp(g_yaris_seat.load(std::memory_order_relaxed),
                                    0, static_cast<int>(YarisCabin::kNumSeats) - 1);
        const bool align = g_yaris_align.load(std::memory_order_relaxed);
        const bool deck  = g_yaris_rear_deck.load(std::memory_order_relaxed);
        std::snprintf(line1, sizeof(line1),
            "Mode: 2008 Yaris RHD (%s)   |   Seat: %s",
            deck ? "Sedan 6x9\" Deck" : "Hatchback 4-Spk",
            YarisCabin::kSeats[seat].name);
        std::snprintf(line2, sizeof(line2),
            "Focus: %s   |   Stream: %d Hz, %d-bit   |   Full-Band (No XO)",
            align ? "Time-Aligned" : "Physical Delay", sr, bps);
    } else {
        const double lx = g_listener_x.load(std::memory_order_relaxed);
        const double ly = g_listener_y.load(std::memory_order_relaxed);
        const double sx = g_source_x.load(std::memory_order_relaxed);
        const double sy = g_source_y.load(std::memory_order_relaxed);
        const double dist   = BinauralPanner::compute_distance(lx, ly, sx, sy);
        const double az_rad = BinauralPanner::compute_azimuth_rad(lx, ly, sx, sy);
        const double az_deg = az_rad * (180.0 / std::numbers::pi);
        const double itd_ms = BinauralPanner::compute_itd_sec(az_rad) * 1000.0;

        std::snprintf(line1, sizeof(line1),
            "Mode: %s   |   Distance: %.2f m   |   Azimuth: %+.1f deg",
            (mode == static_cast<int>(PluginMode::Concert)) ? "Concert (24m x 18m)" : "Room (6m x 5m)",
            dist, az_deg);
        std::snprintf(line2, sizeof(line2),
            "ITD: %+.3f ms   |   Stream: %d Hz, %d-bit   |   Drag Listener or Source",
            itd_ms, sr, bps);
    }

    SetWindowTextA(g_readout_1, line1);
    SetWindowTextA(g_readout_2, line2);
}

// --- Aspect-Preserving World-to-Screen Mapper ---
struct WorldMap {
    int left, top, width, height;
    double min_x, max_x, min_y, max_y;

    static WorldMap make(const RECT& rc, double min_x, double max_x, double min_y, double max_y,
                         int pad_x, int pad_top, int pad_bottom) noexcept {
        const double span_x = max_x - min_x;
        const double span_y = max_y - min_y;
        const double avail_w = std::max(40.0, static_cast<double>(rc.right - rc.left - pad_x * 2));
        const double avail_h = std::max(40.0, static_cast<double>(rc.bottom - rc.top - pad_top - pad_bottom));
        const double scale = std::min(avail_w / span_x, avail_h / span_y);
        const int w = static_cast<int>(std::lround(span_x * scale));
        const int h = static_cast<int>(std::lround(span_y * scale));
        const int l = (static_cast<int>(rc.right - rc.left) - w) / 2;
        const int t = pad_top + (static_cast<int>(avail_h) - h) / 2;
        return { l, t, w, h, min_x, max_x, min_y, max_y };
    }

    POINT to_px(double wx, double wy) const noexcept {
        const double nx = (wx - min_x) / (max_x - min_x);
        const double ny = (max_y - wy) / (max_y - min_y);
        return {
            left + static_cast<int>(std::lround(nx * width)),
            top  + static_cast<int>(std::lround(ny * height))
        };
    }

    void to_world(int px, int py, double& wx, double& wy) const noexcept {
        const double nx = static_cast<double>(px - left) / static_cast<double>(width);
        const double ny = static_cast<double>(py - top) / static_cast<double>(height);
        wx = std::clamp(min_x + nx * (max_x - min_x), min_x, max_x);
        wy = std::clamp(max_y - ny * (max_y - min_y), min_y, max_y);
    }
};

// --- Shared Seat Circle Renderer ---
template <std::size_t N>
static void draw_seats(HDC hdc, const WorldMap& map, const std::array<SeatPos, N>& seats, int active_seat) {
    if (g_bold_font) SelectObject(hdc, g_bold_font);
    for (std::size_t i = 0; i < N; ++i) {
        const auto& seat = seats[i];
        const POINT pt = map.to_px(seat.x, seat.y);
        const bool is_active = (static_cast<int>(i) == active_seat);

        if (is_active) {
            HPEN ring_pn = CreatePen(PS_SOLID, 2, RGB(255, 232, 128));
            HBRUSH ring_br = CreateSolidBrush(RGB(68, 92, 126));
            SelectObject(hdc, ring_pn);
            SelectObject(hdc, ring_br);
            Ellipse(hdc, pt.x - 20, pt.y - 20, pt.x + 20, pt.y + 20);
            POINT arrow[3] = { { pt.x, pt.y - 29 }, { pt.x - 6, pt.y - 20 }, { pt.x + 6, pt.y - 20 } };
            Polygon(hdc, arrow, 3);
            DeleteObject(ring_pn);
            DeleteObject(ring_br);
        }

        HBRUSH s_br = CreateSolidBrush(is_active ? RGB(66, 178, 255) : RGB(48, 58, 76));
        HPEN s_pn = CreatePen(PS_SOLID, is_active ? 2 : 1, is_active ? RGB(240, 250, 255) : RGB(130, 148, 175));
        SelectObject(hdc, s_pn);
        SelectObject(hdc, s_br);
        Ellipse(hdc, pt.x - 14, pt.y - 14, pt.x + 14, pt.y + 14);
        DeleteObject(s_br);
        DeleteObject(s_pn);

        SetTextColor(hdc, is_active ? RGB(255, 255, 255) : RGB(205, 218, 236));
        RECT tr{ pt.x - 14, pt.y - 14, pt.x + 14, pt.y + 14 };
        DrawTextA(hdc, seat.short_label, -1, &tr, DT_CENTER | DT_VCENTER | DT_SINGLELINE);
    }
}

// --- Paint: Room / Concert 2D Drag Stage ---
static void paint_stage_canvas(HDC hdc, const RECT& rc, int mode) {
    const StageBounds& b = get_stage_bounds(mode);
    const WorldMap map = WorldMap::make(rc, b.min_x, b.max_x, b.min_y, b.max_y, 18, 18, 18);

    HPEN grid_pen = CreatePen(PS_SOLID, 1, RGB(34, 42, 56));
    HGDIOBJ old_pen = SelectObject(hdc, grid_pen);
    for (double x = std::ceil(b.min_x / b.grid_step) * b.grid_step; x <= b.max_x + 1e-6; x += b.grid_step) {
        const POINT p0 = map.to_px(x, b.min_y);
        const POINT p1 = map.to_px(x, b.max_y);
        MoveToEx(hdc, p0.x, p0.y, nullptr); LineTo(hdc, p1.x, p1.y);
    }
    for (double y = std::ceil(b.min_y / b.grid_step) * b.grid_step; y <= b.max_y + 1e-6; y += b.grid_step) {
        const POINT p0 = map.to_px(b.min_x, y);
        const POINT p1 = map.to_px(b.max_x, y);
        MoveToEx(hdc, p0.x, p0.y, nullptr); LineTo(hdc, p1.x, p1.y);
    }

    HPEN axis_pen = CreatePen(PS_SOLID, 1, RGB(58, 72, 96));
    SelectObject(hdc, axis_pen);
    {
        const POINT x0 = map.to_px(0.0, b.min_y), x1 = map.to_px(0.0, b.max_y);
        MoveToEx(hdc, x0.x, x0.y, nullptr); LineTo(hdc, x1.x, x1.y);
        const POINT y0 = map.to_px(b.min_x, 0.0), y1 = map.to_px(b.max_x, 0.0);
        MoveToEx(hdc, y0.x, y0.y, nullptr); LineTo(hdc, y1.x, y1.y);
    }

    HPEN border_pen = CreatePen(PS_SOLID, 2, mode == 1 ? RGB(105, 92, 160) : RGB(68, 118, 148));
    SelectObject(hdc, border_pen);
    HGDIOBJ old_brush = SelectObject(hdc, GetStockObject(NULL_BRUSH));
    Rectangle(hdc, map.left, map.top, map.left + map.width, map.top + map.height);

    const double lx = g_listener_x.load(std::memory_order_relaxed);
    const double ly = g_listener_y.load(std::memory_order_relaxed);
    const double sx = g_source_x.load(std::memory_order_relaxed);
    const double sy = g_source_y.load(std::memory_order_relaxed);
    const POINT pl = map.to_px(lx, ly);
    const POINT ps = map.to_px(sx, sy);

    SaveDC(hdc);
    IntersectClipRect(hdc, map.left, map.top, map.left + map.width, map.top + map.height);

    HPEN ring_pen = CreatePen(PS_DOT, 1, RGB(46, 62, 86));
    SelectObject(hdc, ring_pen);
    const double px_per_m = static_cast<double>(map.width) / (b.max_x - b.min_x);
    for (int k = 1; k <= 5; ++k) {
        const int rad = static_cast<int>(std::lround(k * b.ring_step * px_per_m));
        Ellipse(hdc, pl.x - rad, pl.y - rad, pl.x + rad, pl.y + rad);
    }

    const double dist = BinauralPanner::compute_distance(lx, ly, sx, sy);
    const double az   = BinauralPanner::compute_azimuth_rad(lx, ly, sx, sy);
    const double sp_rad = kSpeakerSpreadDeg * (std::numbers::pi / 180.0);
    const POINT pvl = map.to_px(lx + dist * std::sin(az - sp_rad), ly + dist * std::cos(az - sp_rad));
    const POINT pvr = map.to_px(lx + dist * std::sin(az + sp_rad), ly + dist * std::cos(az + sp_rad));

    HPEN vspk_pen = CreatePen(PS_DASH, 1, RGB(96, 128, 138));
    SelectObject(hdc, vspk_pen);
    MoveToEx(hdc, pl.x, pl.y, nullptr); LineTo(hdc, pvl.x, pvl.y);
    MoveToEx(hdc, pl.x, pl.y, nullptr); LineTo(hdc, pvr.x, pvr.y);

    HPEN link_pen = CreatePen(PS_SOLID, 2, RGB(82, 190, 220));
    SelectObject(hdc, link_pen);
    MoveToEx(hdc, pl.x, pl.y, nullptr); LineTo(hdc, ps.x, ps.y);

    HBRUSH vspk_brush = CreateSolidBrush(RGB(120, 190, 175));
    HPEN vspk_outline = CreatePen(PS_SOLID, 1, RGB(180, 235, 220));
    SelectObject(hdc, vspk_outline);
    SelectObject(hdc, vspk_brush);
    Ellipse(hdc, pvl.x - 5, pvl.y - 5, pvl.x + 5, pvl.y + 5);
    Ellipse(hdc, pvr.x - 5, pvr.y - 5, pvr.x + 5, pvr.y + 5);
    RestoreDC(hdc, -1);

    SetBkMode(hdc, TRANSPARENT);
    HFONT old_font = g_ui_font ? static_cast<HFONT>(SelectObject(hdc, g_ui_font)) : nullptr;
    SetTextColor(hdc, RGB(120, 140, 170));
    TextOutA(hdc, map.left + map.width / 2 - 26, map.top + 4, "FRONT (+y)", 10);

    HBRUSH lis_brush = CreateSolidBrush(g_drag == DragTarget::Listener ? RGB(120, 210, 255) : RGB(62, 165, 245));
    HPEN lis_pen = CreatePen(PS_SOLID, 2, RGB(210, 240, 255));
    SelectObject(hdc, lis_pen);
    SelectObject(hdc, lis_brush);
    Ellipse(hdc, pl.x - 16, pl.y - 4, pl.x - 10, pl.y + 4);
    Ellipse(hdc, pl.x + 10, pl.y - 4, pl.x + 16, pl.y + 4);
    Ellipse(hdc, pl.x - 12, pl.y - 12, pl.x + 12, pl.y + 12);
    POINT tri[3] = { { pl.x, pl.y - 22 }, { pl.x - 6, pl.y - 12 }, { pl.x + 6, pl.y - 12 } };
    Polygon(hdc, tri, 3);
    SetTextColor(hdc, RGB(195, 228, 255));
    TextOutA(hdc, pl.x - 24, pl.y + 15, "Listener", 8);

    HBRUSH halo_brush = CreateSolidBrush(g_drag == DragTarget::Source ? RGB(110, 72, 28) : RGB(78, 52, 24));
    HPEN halo_pen = CreatePen(PS_SOLID, 1, RGB(220, 140, 50));
    SelectObject(hdc, halo_pen);
    SelectObject(hdc, halo_brush);
    Ellipse(hdc, ps.x - 18, ps.y - 18, ps.x + 18, ps.y + 18);

    HBRUSH src_brush = CreateSolidBrush(g_drag == DragTarget::Source ? RGB(255, 210, 110) : RGB(255, 162, 58));
    HPEN src_pen = CreatePen(PS_SOLID, 2, RGB(255, 238, 195));
    SelectObject(hdc, src_pen);
    SelectObject(hdc, src_brush);
    Ellipse(hdc, ps.x - 10, ps.y - 10, ps.x + 10, ps.y + 10);
    SetTextColor(hdc, RGB(255, 218, 150));
    TextOutA(hdc, ps.x - 20, ps.y - 34, "Source", 6);
    SetTextColor(hdc, RGB(145, 215, 200));
    TextOutA(hdc, pvl.x - 14, pvl.y - 18, "vL", 2);
    TextOutA(hdc, pvr.x + 4,  pvr.y - 18, "vR", 2);

    if (old_font) SelectObject(hdc, old_font);
    SelectObject(hdc, old_brush);
    SelectObject(hdc, old_pen);
    DeleteObject(grid_pen); DeleteObject(axis_pen); DeleteObject(border_pen);
    DeleteObject(ring_pen); DeleteObject(vspk_pen); DeleteObject(link_pen);
    DeleteObject(vspk_brush); DeleteObject(vspk_outline);
    DeleteObject(lis_brush); DeleteObject(lis_pen);
    DeleteObject(halo_brush); DeleteObject(halo_pen);
    DeleteObject(src_brush); DeleteObject(src_pen);
}

// --- Paint: W223 S-Class (RHD) Top-Down Sedan Canvas ---
static WorldMap make_sclass_map(const RECT& rc) noexcept {
    return WorldMap::make(rc, -1.0, 1.0, -1.3, 1.2, 16, 12, 34);
}

static COLORREF driver_color(CabinDriverKind t) noexcept {
    switch (t) {
        case CabinDriverKind::Sub:
        case CabinDriverKind::Woofer:   return RGB(72, 152, 255);
        case CabinDriverKind::Mid:      return RGB(72, 212, 128);
        case CabinDriverKind::Tweeter:  return RGB(255, 164, 58);
        case CabinDriverKind::Overhead:
        case CabinDriverKind::Headrest: return RGB(68, 224, 232);
    }
    return RGB(200, 200, 200);
}

static void paint_sclass_canvas(HDC hdc, const RECT& rc) {
    const WorldMap map = make_sclass_map(rc);
    HGDIOBJ old_pen = SelectObject(hdc, GetStockObject(NULL_PEN));
    HGDIOBJ old_brush = SelectObject(hdc, GetStockObject(NULL_BRUSH));
    SetBkMode(hdc, TRANSPARENT);
    HFONT old_font = g_ui_font ? static_cast<HFONT>(SelectObject(hdc, g_ui_font)) : nullptr;

    HPEN grid_pen = CreatePen(PS_SOLID, 1, RGB(28, 34, 46));
    SelectObject(hdc, grid_pen);
    for (double x = -1.0; x <= 1.01; x += 0.5) {
        const POINT p0 = map.to_px(x, -1.3), p1 = map.to_px(x, 1.2);
        MoveToEx(hdc, p0.x, p0.y, nullptr); LineTo(hdc, p1.x, p1.y);
    }
    for (double y = -1.0; y <= 1.01; y += 0.5) {
        const POINT p0 = map.to_px(-1.0, y), p1 = map.to_px(1.0, y);
        MoveToEx(hdc, p0.x, p0.y, nullptr); LineTo(hdc, p1.x, p1.y);
    }

    const POINT body_tl = map.to_px(-0.92, 1.15), body_br = map.to_px(0.92, -1.24);
    HBRUSH body_brush = CreateSolidBrush(RGB(34, 40, 52));
    HPEN body_pen = CreatePen(PS_SOLID, 2, RGB(112, 128, 156));
    SelectObject(hdc, body_pen); SelectObject(hdc, body_brush);
    RoundRect(hdc, body_tl.x, body_tl.y, body_br.x, body_br.y, 68, 86);

    const POINT ml_tl = map.to_px(-0.99, 0.58), ml_br = map.to_px(-0.88, 0.43);
    const POINT mr_tl = map.to_px( 0.88, 0.58), mr_br = map.to_px( 0.99, 0.43);
    RoundRect(hdc, ml_tl.x, ml_tl.y, ml_br.x, ml_br.y, 8, 8);
    RoundRect(hdc, mr_tl.x, mr_tl.y, mr_br.x, mr_br.y, 8, 8);

    const POINT cab_tl = map.to_px(-0.79, 0.98), cab_br = map.to_px(0.79, -1.08);
    HBRUSH cab_brush = CreateSolidBrush(RGB(22, 27, 36));
    HPEN cab_pen = CreatePen(PS_SOLID, 1, RGB(78, 94, 120));
    SelectObject(hdc, cab_pen); SelectObject(hdc, cab_brush);
    RoundRect(hdc, cab_tl.x, cab_tl.y, cab_br.x, cab_br.y, 38, 44);

    HPEN glass_pen = CreatePen(PS_SOLID, 2, RGB(88, 134, 170));
    SelectObject(hdc, glass_pen);
    const POINT ws_l = map.to_px(-0.74, 0.76), ws_r = map.to_px(0.74, 0.76);
    const POINT rw_l = map.to_px(-0.70, -0.94), rw_r = map.to_px(0.70, -0.94);
    MoveToEx(hdc, ws_l.x, ws_l.y, nullptr); LineTo(hdc, ws_r.x, ws_r.y);
    MoveToEx(hdc, rw_l.x, rw_l.y, nullptr); LineTo(hdc, rw_r.x, rw_r.y);

    HPEN trim_pen = CreatePen(PS_SOLID, 1, RGB(64, 76, 98));
    HBRUSH seat_brush = CreateSolidBrush(RGB(36, 44, 58));
    SelectObject(hdc, trim_pen); SelectObject(hdc, seat_brush);
    const POINT dash_tl = map.to_px(-0.74, 0.92), dash_br = map.to_px(0.74, 0.62);
    RoundRect(hdc, dash_tl.x, dash_tl.y, dash_br.x, dash_br.y, 14, 14);
    const POINT con_tl = map.to_px(-0.14, 0.62), con_br = map.to_px(0.14, -0.40);
    RoundRect(hdc, con_tl.x, con_tl.y, con_br.x, con_br.y, 10, 10);

    const POINT fl_tl = map.to_px(-0.62, 0.36), fl_br = map.to_px(-0.15, -0.06);
    const POINT fr_tl = map.to_px( 0.15, 0.36), fr_br = map.to_px( 0.62, -0.06);
    const POINT rr_tl = map.to_px(-0.64, -0.46), rr_br = map.to_px( 0.64, -0.88);
    RoundRect(hdc, fl_tl.x, fl_tl.y, fl_br.x, fl_br.y, 16, 16);
    RoundRect(hdc, fr_tl.x, fr_tl.y, fr_br.x, fr_br.y, 16, 16);
    RoundRect(hdc, rr_tl.x, rr_tl.y, rr_br.x, rr_br.y, 20, 20);

    const POINT sw = map.to_px(SClassCabin::kSteeringWheelX, SClassCabin::kSteeringWheelY);
    HPEN sw_pen = CreatePen(PS_SOLID, 2, RGB(180, 196, 222));
    SelectObject(hdc, sw_pen); SelectObject(hdc, GetStockObject(NULL_BRUSH));
    Ellipse(hdc, sw.x - 13, sw.y - 13, sw.x + 13, sw.y + 13);
    MoveToEx(hdc, sw.x - 11, sw.y, nullptr); LineTo(hdc, sw.x + 11, sw.y);
    MoveToEx(hdc, sw.x, sw.y, nullptr);      LineTo(hdc, sw.x, sw.y + 11);

    SetTextColor(hdc, RGB(128, 148, 178));
    const POINT front_pt = map.to_px(0.0, 1.15);
    TextOutA(hdc, front_pt.x - 32, front_pt.y - 14, "FRONT (+Y)", 10);
    TextOutA(hdc, sw.x - 12, sw.y - 28, "RHD", 3);

    for (std::size_t i = 0; i < SClassCabin::kNumSpeakers; ++i) {
        const auto& sp = SClassCabin::kSpeakers[i];
        const POINT pt = map.to_px(sp.x, sp.y);
        const int r = (sp.kind == CabinDriverKind::Sub) ? 8 : (sp.kind == CabinDriverKind::Woofer ? 7 : 5);
        HBRUSH sp_br = CreateSolidBrush(driver_color(sp.kind));
        HPEN sp_pn = CreatePen(PS_SOLID, 1, RGB(235, 245, 255));
        SelectObject(hdc, sp_pn); SelectObject(hdc, sp_br);
        Ellipse(hdc, pt.x - r, pt.y - r, pt.x + r, pt.y + r);
        DeleteObject(sp_br); DeleteObject(sp_pn);
    }

    const int active = std::clamp(g_sclass_seat.load(std::memory_order_relaxed),
                                  0, static_cast<int>(SClassCabin::kNumSeats) - 1);
    draw_seats(hdc, map, SClassCabin::kSeats, active);

    if (g_ui_font) SelectObject(hdc, g_ui_font);
    const int ly = rc.bottom - 20;
    auto draw_legend = [&](int x, COLORREF col, const char* text) {
        HBRUSH b = CreateSolidBrush(col);
        HPEN p = CreatePen(PS_SOLID, 1, RGB(220, 230, 245));
        SelectObject(hdc, p); SelectObject(hdc, b);
        Ellipse(hdc, x, ly + 2, x + 10, ly + 12);
        DeleteObject(b); DeleteObject(p);
        SetTextColor(hdc, RGB(180, 194, 214));
        TextOutA(hdc, x + 14, ly - 1, text, static_cast<int>(std::strlen(text)));
    };
    draw_legend(24,  driver_color(CabinDriverKind::Sub),      "Sub/Bass");
    draw_legend(118, driver_color(CabinDriverKind::Mid),      "Midrange");
    draw_legend(214, driver_color(CabinDriverKind::Tweeter),  "Tweeter");
    draw_legend(302, driver_color(CabinDriverKind::Overhead), "Overhead / Headrest");

    if (old_font) SelectObject(hdc, old_font);
    SelectObject(hdc, old_brush); SelectObject(hdc, old_pen);
    DeleteObject(grid_pen); DeleteObject(body_brush); DeleteObject(body_pen);
    DeleteObject(cab_brush); DeleteObject(cab_pen); DeleteObject(glass_pen);
    DeleteObject(trim_pen); DeleteObject(seat_brush); DeleteObject(sw_pen);
}

// --- Paint: 2008 Toyota Yaris (RHD, 4-Speaker Hatchback / Sedan Rear Deck) ---
static WorldMap make_yaris_map(const RECT& rc) noexcept {
    return WorldMap::make(rc, -0.90, 0.90, -1.18, 1.15, 16, 12, 34);
}

static void paint_yaris_canvas(HDC hdc, const RECT& rc) {
    const WorldMap map = make_yaris_map(rc);
    const bool rear_deck = g_yaris_rear_deck.load(std::memory_order_relaxed);
    HGDIOBJ old_pen = SelectObject(hdc, GetStockObject(NULL_PEN));
    HGDIOBJ old_brush = SelectObject(hdc, GetStockObject(NULL_BRUSH));
    SetBkMode(hdc, TRANSPARENT);
    HFONT old_font = g_ui_font ? static_cast<HFONT>(SelectObject(hdc, g_ui_font)) : nullptr;

    HPEN grid_pen = CreatePen(PS_SOLID, 1, RGB(28, 34, 46));
    SelectObject(hdc, grid_pen);
    for (double x = -0.8; x <= 0.81; x += 0.4) {
        const POINT p0 = map.to_px(x, -1.18), p1 = map.to_px(x, 1.15);
        MoveToEx(hdc, p0.x, p0.y, nullptr); LineTo(hdc, p1.x, p1.y);
    }
    for (double y = -1.0; y <= 1.01; y += 0.5) {
        const POINT p0 = map.to_px(-0.90, y), p1 = map.to_px(0.90, y);
        MoveToEx(hdc, p0.x, p0.y, nullptr); LineTo(hdc, p1.x, p1.y);
    }

    // Compact hatchback vs sedan silhouette
    const double body_rear_y = rear_deck ? -1.12 : -1.02;
    const POINT body_tl = map.to_px(-0.80, 1.08), body_br = map.to_px(0.80, body_rear_y);
    HBRUSH body_brush = CreateSolidBrush(RGB(38, 44, 54));
    HPEN body_pen = CreatePen(PS_SOLID, 2, RGB(126, 152, 134));
    SelectObject(hdc, body_pen); SelectObject(hdc, body_brush);
    RoundRect(hdc, body_tl.x, body_tl.y, body_br.x, body_br.y, 64, rear_deck ? 68 : 54);

    // Side mirrors
    const POINT ml_tl = map.to_px(-0.87, 0.52), ml_br = map.to_px(-0.77, 0.38);
    const POINT mr_tl = map.to_px( 0.77, 0.52), mr_br = map.to_px( 0.87, 0.38);
    RoundRect(hdc, ml_tl.x, ml_tl.y, ml_br.x, ml_br.y, 8, 8);
    RoundRect(hdc, mr_tl.x, mr_tl.y, mr_br.x, mr_br.y, 8, 8);

    // Cabin interior bounds (-0.695..+0.695, -0.98..+0.98)
    const POINT cab_tl = map.to_px(YarisCabin::kCabinMinX, YarisCabin::kCabinMaxY);
    const POINT cab_br = map.to_px(YarisCabin::kCabinMaxX, YarisCabin::kCabinMinY);
    HBRUSH cab_brush = CreateSolidBrush(RGB(22, 27, 36));
    HPEN cab_pen = CreatePen(PS_SOLID, 1, RGB(84, 108, 96));
    SelectObject(hdc, cab_pen); SelectObject(hdc, cab_brush);
    RoundRect(hdc, cab_tl.x, cab_tl.y, cab_br.x, cab_br.y, 34, 34);

    // Windshield & rear glass
    HPEN glass_pen = CreatePen(PS_SOLID, 2, RGB(112, 156, 148));
    SelectObject(hdc, glass_pen);
    const POINT ws_l = map.to_px(-0.64, 0.74), ws_r = map.to_px(0.64, 0.74);
    const POINT rw_l = map.to_px(-0.60, rear_deck ? -0.82 : -0.90);
    const POINT rw_r = map.to_px( 0.60, rear_deck ? -0.82 : -0.90);
    MoveToEx(hdc, ws_l.x, ws_l.y, nullptr); LineTo(hdc, ws_r.x, ws_r.y);
    MoveToEx(hdc, rw_l.x, rw_l.y, nullptr); LineTo(hdc, rw_r.x, rw_r.y);

    // Dash & seats
    HPEN trim_pen = CreatePen(PS_SOLID, 1, RGB(66, 78, 94));
    HBRUSH seat_brush = CreateSolidBrush(RGB(36, 44, 56));
    SelectObject(hdc, trim_pen); SelectObject(hdc, seat_brush);
    const POINT dash_tl = map.to_px(-0.65, 0.92), dash_br = map.to_px(0.65, 0.60);
    RoundRect(hdc, dash_tl.x, dash_tl.y, dash_br.x, dash_br.y, 14, 14);
    const POINT fl_tl = map.to_px(-0.56, 0.34), fl_br = map.to_px(-0.12, -0.06);
    const POINT fr_tl = map.to_px( 0.12, 0.34), fr_br = map.to_px( 0.56, -0.06);
    const POINT rr_tl = map.to_px(-0.58, -0.40), rr_br = map.to_px( 0.58, -0.78);
    RoundRect(hdc, fl_tl.x, fl_tl.y, fl_br.x, fl_br.y, 14, 14);
    RoundRect(hdc, fr_tl.x, fr_tl.y, fr_br.x, fr_br.y, 14, 14);
    RoundRect(hdc, rr_tl.x, rr_tl.y, rr_br.x, rr_br.y, 18, 18);

    // RHD Steering wheel at (+0.34, +0.45)
    const POINT sw = map.to_px(YarisCabin::kSteeringWheelX, YarisCabin::kSteeringWheelY);
    HPEN sw_pen = CreatePen(PS_SOLID, 2, RGB(180, 196, 222));
    SelectObject(hdc, sw_pen); SelectObject(hdc, GetStockObject(NULL_BRUSH));
    Ellipse(hdc, sw.x - 13, sw.y - 13, sw.x + 13, sw.y + 13);
    MoveToEx(hdc, sw.x - 11, sw.y, nullptr); LineTo(hdc, sw.x + 11, sw.y);
    MoveToEx(hdc, sw.x, sw.y, nullptr);      LineTo(hdc, sw.x, sw.y + 11);

    SetTextColor(hdc, RGB(142, 168, 158));
    const POINT front_pt = map.to_px(0.0, 1.08);
    TextOutA(hdc, front_pt.x - 32, front_pt.y - 14, "FRONT (+Y)", 10);
    TextOutA(hdc, sw.x - 12, sw.y - 28, "RHD", 3);

    // 4 Full-Range Speaker dots (front 6.5" = blue-cyan, rear 5.25" / 6x9" = orange)
    const auto& spks = YarisCabin::speakers_for(rear_deck);
    for (std::size_t i = 0; i < YarisCabin::kNumSpeakers; ++i) {
        const auto& sp = spks[i];
        const POINT pt = map.to_px(sp.x, sp.y);
        const bool is_front = (i < 2);
        const int r = (rear_deck && !is_front) ? 9 : 8;
        HBRUSH sp_br = CreateSolidBrush(is_front ? RGB(72, 185, 255) : RGB(255, 168, 62));
        HPEN sp_pn = CreatePen(PS_SOLID, 2, RGB(238, 246, 255));
        SelectObject(hdc, sp_pn); SelectObject(hdc, sp_br);
        if (rear_deck && !is_front) {
            // Draw oval 6x9" rear deck speaker shape
            Ellipse(hdc, pt.x - 12, pt.y - 7, pt.x + 12, pt.y + 7);
        } else {
            Ellipse(hdc, pt.x - r, pt.y - r, pt.x + r, pt.y + r);
        }
        DeleteObject(sp_br); DeleteObject(sp_pn);
    }

    const int active = std::clamp(g_yaris_seat.load(std::memory_order_relaxed),
                                  0, static_cast<int>(YarisCabin::kNumSeats) - 1);
    draw_seats(hdc, map, YarisCabin::kSeats, active);

    // Legend strip
    if (g_ui_font) SelectObject(hdc, g_ui_font);
    const int ly = rc.bottom - 20;
    auto draw_legend = [&](int x, COLORREF col, const char* text) {
        HBRUSH b = CreateSolidBrush(col);
        HPEN p = CreatePen(PS_SOLID, 1, RGB(220, 230, 245));
        SelectObject(hdc, p); SelectObject(hdc, b);
        Ellipse(hdc, x, ly + 2, x + 10, ly + 12);
        DeleteObject(b); DeleteObject(p);
        SetTextColor(hdc, RGB(180, 194, 214));
        TextOutA(hdc, x + 14, ly - 1, text, static_cast<int>(std::strlen(text)));
    };
    draw_legend(44,  RGB(72, 185, 255), "Front Door 6.5\" (Full-Band)");
    draw_legend(246, RGB(255, 168, 62), rear_deck ? "Rear Deck 6x9\" (Full-Band)" : "Rear Door 5.25\" (Full-Band)");

    if (old_font) SelectObject(hdc, old_font);
    SelectObject(hdc, old_brush); SelectObject(hdc, old_pen);
    DeleteObject(grid_pen); DeleteObject(body_brush); DeleteObject(body_pen);
    DeleteObject(cab_brush); DeleteObject(cab_pen); DeleteObject(glass_pen);
    DeleteObject(trim_pen); DeleteObject(seat_brush); DeleteObject(sw_pen);
}

// --- Paint: Ferrari 458 Spider (RHD, 11-Speaker JBL, Top Up / Top Down) ---
static WorldMap make_458_map(const RECT& rc) noexcept {
    return WorldMap::make(rc, -0.85, 0.85, -0.75, 1.00, 16, 12, 34);
}

static COLORREF f458_driver_color(F458DriverKind k) noexcept {
    switch (k) {
        case F458DriverKind::Woofer:  return RGB(72, 152, 255);  // Blue: 6.5" door woofers
        case F458DriverKind::Mid:     return RGB(72, 212, 128);  // Green: 3" mids
        case F458DriverKind::Tweeter: return RGB(255, 164, 58);  // Orange: tweeters
    }
    return RGB(200, 200, 200);
}

static void paint_458_canvas(HDC hdc, const RECT& rc) {
    const bool top_down = g_458_top_down.load(std::memory_order_relaxed);

    if (top_down) {
        HBRUSH sky = CreateSolidBrush(RGB(28, 40, 56));
        FillRect(hdc, &rc, sky);
        DeleteObject(sky);
    }

    const WorldMap map = make_458_map(rc);
    HGDIOBJ old_pen = SelectObject(hdc, GetStockObject(NULL_PEN));
    HGDIOBJ old_brush = SelectObject(hdc, GetStockObject(NULL_BRUSH));
    SetBkMode(hdc, TRANSPARENT);
    HFONT old_font = g_ui_font ? static_cast<HFONT>(SelectObject(hdc, g_ui_font)) : nullptr;

    HPEN grid_pen = CreatePen(PS_SOLID, 1, top_down ? RGB(40, 54, 72) : RGB(28, 34, 46));
    SelectObject(hdc, grid_pen);
    for (double x = -0.8; x <= 0.81; x += 0.4) {
        const POINT p0 = map.to_px(x, -0.75), p1 = map.to_px(x, 1.00);
        MoveToEx(hdc, p0.x, p0.y, nullptr); LineTo(hdc, p1.x, p1.y);
    }
    for (double y = -0.6; y <= 1.01; y += 0.4) {
        const POINT p0 = map.to_px(-0.85, y), p1 = map.to_px(0.85, y);
        MoveToEx(hdc, p0.x, p0.y, nullptr); LineTo(hdc, p1.x, p1.y);
    }

    // Sleek low-slung Ferrari 458 Spider silhouette (Rosso Corsa accent border)
    const POINT body_tl = map.to_px(-0.78, 0.94), body_br = map.to_px(0.78, -0.68);
    HBRUSH body_brush = CreateSolidBrush(RGB(52, 24, 28));
    HPEN body_pen = CreatePen(PS_SOLID, 2, RGB(214, 58, 52));
    SelectObject(hdc, body_pen); SelectObject(hdc, body_brush);
    RoundRect(hdc, body_tl.x, body_tl.y, body_br.x, body_br.y, 96, 110);

    // Side mirrors
    const POINT ml_tl = map.to_px(-0.85, 0.44), ml_br = map.to_px(-0.74, 0.31);
    const POINT mr_tl = map.to_px( 0.74, 0.44), mr_br = map.to_px( 0.85, 0.31);
    RoundRect(hdc, ml_tl.x, ml_tl.y, ml_br.x, ml_br.y, 10, 10);
    RoundRect(hdc, mr_tl.x, mr_tl.y, mr_br.x, mr_br.y, 10, 10);

    // Cockpit tub (-0.68..+0.68, -0.52..+0.82)
    const POINT cab_tl = map.to_px(Ferrari458Cabin::kCabinMinX, Ferrari458Cabin::kCabinMaxY);
    const POINT cab_br = map.to_px(Ferrari458Cabin::kCabinMaxX, Ferrari458Cabin::kCabinMinY);
    HBRUSH cab_brush = CreateSolidBrush(top_down ? RGB(26, 31, 42) : RGB(20, 23, 30));
    HPEN cab_pen = CreatePen(PS_SOLID, 1, RGB(128, 72, 74));
    SelectObject(hdc, cab_pen); SelectObject(hdc, cab_brush);
    RoundRect(hdc, cab_tl.x, cab_tl.y, cab_br.x, cab_br.y, 50, 56);

    // Rear mid-engine deck outline
    HPEN eng_pen = CreatePen(PS_SOLID, 1, RGB(112, 70, 72));
    SelectObject(hdc, eng_pen);
    const POINT eng_tl = map.to_px(-0.48, -0.54), eng_br = map.to_px(0.48, -0.66);
    RoundRect(hdc, eng_tl.x, eng_tl.y, eng_br.x, eng_br.y, 12, 12);

    // Long swept windshield line
    HPEN glass_pen = CreatePen(PS_SOLID, 2, RGB(120, 168, 204));
    SelectObject(hdc, glass_pen);
    const POINT ws_l = map.to_px(-0.62, 0.54), ws_r = map.to_px(0.62, 0.54);
    MoveToEx(hdc, ws_l.x, ws_l.y, nullptr); LineTo(hdc, ws_r.x, ws_r.y);

    // Dash, center tunnel & 2 racing bucket seats
    HPEN trim_pen = CreatePen(PS_SOLID, 1, RGB(82, 72, 78));
    HBRUSH seat_brush = CreateSolidBrush(RGB(42, 36, 40));
    SelectObject(hdc, trim_pen); SelectObject(hdc, seat_brush);
    const POINT dash_tl = map.to_px(-0.64, 0.78), dash_br = map.to_px(0.64, 0.44);
    RoundRect(hdc, dash_tl.x, dash_tl.y, dash_br.x, dash_br.y, 20, 20);
    const POINT tun_tl = map.to_px(-0.10, 0.44), tun_br = map.to_px(0.10, -0.44);
    RoundRect(hdc, tun_tl.x, tun_tl.y, tun_br.x, tun_br.y, 10, 10);

    const POINT sl_tl = map.to_px(-0.56, 0.14), sl_br = map.to_px(-0.11, -0.34);
    const POINT sr_tl = map.to_px( 0.11, 0.14), sr_br = map.to_px( 0.56, -0.34);
    RoundRect(hdc, sl_tl.x, sl_tl.y, sl_br.x, sl_br.y, 18, 18);
    RoundRect(hdc, sr_tl.x, sr_tl.y, sr_br.x, sr_br.y, 18, 18);

    // Twin roll hoops behind the 2 seats
    HPEN hoop_pen = CreatePen(PS_SOLID, 3, RGB(178, 184, 198));
    SelectObject(hdc, hoop_pen); SelectObject(hdc, GetStockObject(NULL_BRUSH));
    const POINT hl = map.to_px(-0.32, -0.40), hr = map.to_px(0.32, -0.40);
    Arc(hdc, hl.x - 16, hl.y - 10, hl.x + 16, hl.y + 10, hl.x + 16, hl.y, hl.x - 16, hl.y);
    Arc(hdc, hr.x - 16, hr.y - 10, hr.x + 16, hr.y + 10, hr.x + 16, hr.y, hr.x - 16, hr.y);

    // RHD Steering wheel at (+0.32, +0.28)
    const POINT sw = map.to_px(Ferrari458Cabin::kSteeringWheelX, Ferrari458Cabin::kSteeringWheelY);
    HPEN sw_pen = CreatePen(PS_SOLID, 2, RGB(215, 222, 236));
    SelectObject(hdc, sw_pen);
    Ellipse(hdc, sw.x - 14, sw.y - 14, sw.x + 14, sw.y + 14);
    MoveToEx(hdc, sw.x - 12, sw.y, nullptr); LineTo(hdc, sw.x + 12, sw.y);
    MoveToEx(hdc, sw.x, sw.y, nullptr);      LineTo(hdc, sw.x, sw.y + 12);

    // Dashed hardtop outline when TOP UP
    HPEN roof_pen = nullptr;
    if (!top_down) {
        roof_pen = CreatePen(PS_DASH, 2, RGB(180, 196, 224));
        SelectObject(hdc, roof_pen);
        const POINT rt_tl = map.to_px(-0.58, 0.54), rt_br = map.to_px(0.58, -0.42);
        RoundRect(hdc, rt_tl.x, rt_tl.y, rt_br.x, rt_br.y, 28, 28);
    }

    SetTextColor(hdc, top_down ? RGB(175, 210, 240) : RGB(212, 162, 160));
    const POINT front_pt = map.to_px(0.0, 0.94);
    TextOutA(hdc, front_pt.x - 32, front_pt.y - 14, "FRONT (+Y)", 10);
    TextOutA(hdc, sw.x - 12, sw.y - 30, "RHD", 3);
    const char* roof_tag = top_down ? "OPEN AIR (TOP DOWN)" : "HARDTOP CLOSED (TOP UP)";
    const POINT tag_pt = map.to_px(0.0, -0.68);
    TextOutA(hdc, tag_pt.x - (top_down ? 62 : 76), tag_pt.y + 6, roof_tag, static_cast<int>(std::strlen(roof_tag)));

    // 11 JBL color-coded speaker dots
    for (std::size_t i = 0; i < Ferrari458Cabin::kNumSpeakers; ++i) {
        const auto& sp = Ferrari458Cabin::kSpeakers[i];
        const POINT pt = map.to_px(sp.x, sp.y);
        const int r = (sp.kind == F458DriverKind::Woofer) ? 8 : (sp.kind == F458DriverKind::Mid ? 6 : 5);
        HBRUSH sp_br = CreateSolidBrush(f458_driver_color(sp.kind));
        HPEN sp_pn = CreatePen(PS_SOLID, 1, RGB(240, 246, 255));
        SelectObject(hdc, sp_pn); SelectObject(hdc, sp_br);
        Ellipse(hdc, pt.x - r, pt.y - r, pt.x + r, pt.y + r);
        DeleteObject(sp_br); DeleteObject(sp_pn);
    }

    const int active = std::clamp(g_458_seat.load(std::memory_order_relaxed),
                                  0, static_cast<int>(Ferrari458Cabin::kNumSeats) - 1);
    draw_seats(hdc, map, Ferrari458Cabin::kSeats, active);

    if (g_ui_font) SelectObject(hdc, g_ui_font);
    const int ly = rc.bottom - 20;
    auto draw_legend = [&](int x, COLORREF col, const char* text) {
        HBRUSH b = CreateSolidBrush(col);
        HPEN p = CreatePen(PS_SOLID, 1, RGB(220, 230, 245));
        SelectObject(hdc, p); SelectObject(hdc, b);
        Ellipse(hdc, x, ly + 2, x + 10, ly + 12);
        DeleteObject(b); DeleteObject(p);
        SetTextColor(hdc, RGB(192, 202, 218));
        TextOutA(hdc, x + 14, ly - 1, text, static_cast<int>(std::strlen(text)));
    };
    draw_legend(54,  f458_driver_color(F458DriverKind::Woofer),  "6.5\" Woofer");
    draw_legend(186, f458_driver_color(F458DriverKind::Mid),     "3\" Midrange");
    draw_legend(316, f458_driver_color(F458DriverKind::Tweeter), "Tweeter");

    if (old_font) SelectObject(hdc, old_font);
    SelectObject(hdc, old_brush); SelectObject(hdc, old_pen);
    DeleteObject(grid_pen); DeleteObject(body_brush); DeleteObject(body_pen);
    DeleteObject(cab_brush); DeleteObject(cab_pen); DeleteObject(eng_pen);
    DeleteObject(glass_pen); DeleteObject(trim_pen); DeleteObject(seat_brush);
    DeleteObject(hoop_pen); DeleteObject(sw_pen);
    if (roof_pen) DeleteObject(roof_pen);
}

static void paint_canvas(HWND hwnd, HDC target_dc) {
    RECT rc{};
    GetClientRect(hwnd, &rc);
    const int cw = std::max(1, static_cast<int>(rc.right - rc.left));
    const int ch = std::max(1, static_cast<int>(rc.bottom - rc.top));

    HDC hdc = CreateCompatibleDC(target_dc);
    HBITMAP bmp = CreateCompatibleBitmap(target_dc, cw, ch);
    HGDIOBJ old_bmp = SelectObject(hdc, bmp);

    HBRUSH bg = CreateSolidBrush(RGB(18, 22, 30));
    FillRect(hdc, &rc, bg);
    DeleteObject(bg);

    const int mode = g_mode.load(std::memory_order_relaxed);
    if (mode == static_cast<int>(PluginMode::SClass)) {
        paint_sclass_canvas(hdc, rc);
    } else if (mode == static_cast<int>(PluginMode::Yaris)) {
        paint_yaris_canvas(hdc, rc);
    } else if (mode == static_cast<int>(PluginMode::F458)) {
        paint_458_canvas(hdc, rc);
    } else {
        paint_stage_canvas(hdc, rc, mode);
    }

    BitBlt(target_dc, 0, 0, cw, ch, hdc, 0, 0, SRCCOPY);
    SelectObject(hdc, old_bmp);
    DeleteObject(bmp);
    DeleteDC(hdc);
}

template <std::size_t N>
static int hit_test_seats(int mx, int my, const WorldMap& map, const std::array<SeatPos, N>& seats) noexcept {
    int best_seat = -1;
    int best_d2 = 24 * 24;
    for (std::size_t i = 0; i < N; ++i) {
        const POINT pt = map.to_px(seats[i].x, seats[i].y);
        const int dx = mx - pt.x;
        const int dy = my - pt.y;
        const int d2 = dx * dx + dy * dy;
        if (d2 <= best_d2) {
            best_d2 = d2;
            best_seat = static_cast<int>(i);
        }
    }
    return best_seat;
}

static LRESULT CALLBACK CanvasWndProc(HWND hwnd, UINT msg, WPARAM wParam, LPARAM lParam) {
    switch (msg) {
        case WM_ERASEBKGND:
            return 1;
        case WM_PAINT: {
            PAINTSTRUCT ps{};
            HDC dc = BeginPaint(hwnd, &ps);
            paint_canvas(hwnd, dc);
            EndPaint(hwnd, &ps);
            return 0;
        }
        case WM_LBUTTONDOWN: {
            RECT rc{};
            GetClientRect(hwnd, &rc);
            const int mx = static_cast<short>(LOWORD(lParam));
            const int my = static_cast<short>(HIWORD(lParam));
            const int mode = g_mode.load(std::memory_order_relaxed);

            if (mode == static_cast<int>(PluginMode::SClass)) {
                const int hit = hit_test_seats(mx, my, make_sclass_map(rc), SClassCabin::kSeats);
                if (hit >= 0) {
                    g_sclass_seat.store(hit, std::memory_order_relaxed);
                    update_readout();
                    InvalidateRect(hwnd, nullptr, FALSE);
                }
                return 0;
            }
            if (mode == static_cast<int>(PluginMode::Yaris)) {
                const int hit = hit_test_seats(mx, my, make_yaris_map(rc), YarisCabin::kSeats);
                if (hit >= 0) {
                    g_yaris_seat.store(hit, std::memory_order_relaxed);
                    update_readout();
                    InvalidateRect(hwnd, nullptr, FALSE);
                }
                return 0;
            }
            if (mode == static_cast<int>(PluginMode::F458)) {
                const int hit = hit_test_seats(mx, my, make_458_map(rc), Ferrari458Cabin::kSeats);
                if (hit >= 0) {
                    g_458_seat.store(hit, std::memory_order_relaxed);
                    update_readout();
                    InvalidateRect(hwnd, nullptr, FALSE);
                }
                return 0;
            }

            const StageBounds& b = get_stage_bounds(mode);
            const WorldMap map = WorldMap::make(rc, b.min_x, b.max_x, b.min_y, b.max_y, 18, 18, 18);
            const POINT ps = map.to_px(g_source_x.load(std::memory_order_relaxed),
                                       g_source_y.load(std::memory_order_relaxed));
            const POINT pl = map.to_px(g_listener_x.load(std::memory_order_relaxed),
                                       g_listener_y.load(std::memory_order_relaxed));

            const double ds = std::hypot(static_cast<double>(mx - ps.x), static_cast<double>(my - ps.y));
            const double dl = std::hypot(static_cast<double>(mx - pl.x), static_cast<double>(my - pl.y));
            if (ds <= 22.0 && ds <= dl) {
                g_drag = DragTarget::Source;
                SetCapture(hwnd);
                InvalidateRect(hwnd, nullptr, FALSE);
            } else if (dl <= 22.0) {
                g_drag = DragTarget::Listener;
                SetCapture(hwnd);
                InvalidateRect(hwnd, nullptr, FALSE);
            }
            return 0;
        }
        case WM_MOUSEMOVE: {
            if (g_drag != DragTarget::None) {
                const int mode = g_mode.load(std::memory_order_relaxed);
                if (mode == static_cast<int>(PluginMode::Room) || mode == static_cast<int>(PluginMode::Concert)) {
                    RECT rc{};
                    GetClientRect(hwnd, &rc);
                    const StageBounds& b = get_stage_bounds(mode);
                    const WorldMap map = WorldMap::make(rc, b.min_x, b.max_x, b.min_y, b.max_y, 18, 18, 18);
                    double wx = 0.0, wy = 0.0;
                    map.to_world(static_cast<short>(LOWORD(lParam)), static_cast<short>(HIWORD(lParam)), wx, wy);
                    if (g_drag == DragTarget::Source) {
                        g_source_x.store(wx, std::memory_order_relaxed);
                        g_source_y.store(wy, std::memory_order_relaxed);
                    } else {
                        g_listener_x.store(wx, std::memory_order_relaxed);
                        g_listener_y.store(wy, std::memory_order_relaxed);
                    }
                    update_readout();
                    InvalidateRect(hwnd, nullptr, FALSE);
                }
            }
            return 0;
        }
        case WM_LBUTTONUP:
            if (g_drag != DragTarget::None) {
                g_drag = DragTarget::None;
                ReleaseCapture();
                InvalidateRect(hwnd, nullptr, FALSE);
            }
            return 0;
        case WM_CAPTURECHANGED:
            g_drag = DragTarget::None;
            InvalidateRect(hwnd, nullptr, FALSE);
            return 0;
    }
    return DefWindowProcA(hwnd, msg, wParam, lParam);
}

// --- Main Configuration Window ---
static LRESULT CALLBACK ConfigWndProc(HWND hwnd, UINT msg, WPARAM wParam, LPARAM lParam) {
    switch (msg) {
        case WM_CREATE: {
            g_ui_font = CreateFontA(
                14, 0, 0, 0, FW_NORMAL, FALSE, FALSE, FALSE,
                DEFAULT_CHARSET, OUT_DEFAULT_PRECIS, CLIP_DEFAULT_PRECIS,
                CLEARTYPE_QUALITY, DEFAULT_PITCH | FF_SWISS, "Segoe UI"
            );
            g_bold_font = CreateFontA(
                13, 0, 0, 0, FW_BOLD, FALSE, FALSE, FALSE,
                DEFAULT_CHARSET, OUT_DEFAULT_PRECIS, CLIP_DEFAULT_PRECIS,
                CLEARTYPE_QUALITY, DEFAULT_PITCH | FF_SWISS, "Segoe UI"
            );

            // Row 1: 5 Mode Radio Buttons
            g_radio_room = CreateWindowA(
                "BUTTON", "Room",
                WS_VISIBLE | WS_CHILD | BS_AUTORADIOBUTTON | WS_GROUP,
                16, 12, 66, 22, hwnd, reinterpret_cast<HMENU>(static_cast<INT_PTR>(kIdRadioRoom)),
                nullptr, nullptr
            );
            g_radio_hall = CreateWindowA(
                "BUTTON", "Concert",
                WS_VISIBLE | WS_CHILD | BS_AUTORADIOBUTTON,
                84, 12, 78, 22, hwnd, reinterpret_cast<HMENU>(static_cast<INT_PTR>(kIdRadioConcert)),
                nullptr, nullptr
            );
            g_radio_sclass = CreateWindowA(
                "BUTTON", "S-Class (RHD)",
                WS_VISIBLE | WS_CHILD | BS_AUTORADIOBUTTON,
                166, 12, 114, 22, hwnd, reinterpret_cast<HMENU>(static_cast<INT_PTR>(kIdRadioSClass)),
                nullptr, nullptr
            );
            g_radio_yaris = CreateWindowA(
                "BUTTON", "Yaris (RHD)",
                WS_VISIBLE | WS_CHILD | BS_AUTORADIOBUTTON,
                284, 12, 102, 22, hwnd, reinterpret_cast<HMENU>(static_cast<INT_PTR>(kIdRadioYaris)),
                nullptr, nullptr
            );
            g_radio_f458 = CreateWindowA(
                "BUTTON", "458 Spider (RHD)",
                WS_VISIBLE | WS_CHILD | BS_AUTORADIOBUTTON,
                388, 12, 124, 22, hwnd, reinterpret_cast<HMENU>(static_cast<INT_PTR>(kIdRadioF458)),
                nullptr, nullptr
            );

            // Row 2: Contextual Controls
            g_btn_reset = CreateWindowA(
                "BUTTON", "Reset Positions",
                WS_VISIBLE | WS_CHILD | BS_PUSHBUTTON,
                20, 38, 124, 24, hwnd, reinterpret_cast<HMENU>(static_cast<INT_PTR>(kIdBtnReset)),
                nullptr, nullptr
            );
            g_chk_sclass_al = CreateWindowA(
                "BUTTON", "Time Alignment (Seat Focus)",
                WS_VISIBLE | WS_CHILD | BS_AUTOCHECKBOX,
                20, 38, 220, 22, hwnd, reinterpret_cast<HMENU>(static_cast<INT_PTR>(kIdChkSClassAlign)),
                nullptr, nullptr
            );
            g_chk_yaris_al = CreateWindowA(
                "BUTTON", "Time Alignment (Seat Focus)",
                WS_VISIBLE | WS_CHILD | BS_AUTOCHECKBOX,
                20, 38, 220, 22, hwnd, reinterpret_cast<HMENU>(static_cast<INT_PTR>(kIdChkYarisAlign)),
                nullptr, nullptr
            );
            g_chk_yaris_deck = CreateWindowA(
                "BUTTON", "Sedan Rear Deck (6x9\" Speakers)",
                WS_VISIBLE | WS_CHILD | BS_AUTOCHECKBOX,
                250, 38, 240, 22, hwnd, reinterpret_cast<HMENU>(static_cast<INT_PTR>(kIdChkYarisDeck)),
                nullptr, nullptr
            );
            g_chk_458_al = CreateWindowA(
                "BUTTON", "Time Alignment (Seat Focus)",
                WS_VISIBLE | WS_CHILD | BS_AUTOCHECKBOX,
                20, 38, 220, 22, hwnd, reinterpret_cast<HMENU>(static_cast<INT_PTR>(kIdChk458Align)),
                nullptr, nullptr
            );
            g_btn_458_roof = CreateWindowA(
                "BUTTON", "Roof: TOP UP (Hardtop)",
                WS_VISIBLE | WS_CHILD | BS_PUSHBUTTON,
                274, 37, 216, 25, hwnd, reinterpret_cast<HMENU>(static_cast<INT_PTR>(kIdBtn458Roof)),
                nullptr, nullptr
            );

            const int cur_mode = g_mode.load(std::memory_order_relaxed);
            HWND checked = (cur_mode == 4) ? g_radio_f458
                         : (cur_mode == 3) ? g_radio_yaris
                         : (cur_mode == 2) ? g_radio_sclass
                         : (cur_mode == 1) ? g_radio_hall : g_radio_room;
            SendMessageA(checked, BM_SETCHECK, BST_CHECKED, 0);
            SendMessageA(g_chk_sclass_al,  BM_SETCHECK, g_sclass_align.load(std::memory_order_relaxed)    ? BST_CHECKED : BST_UNCHECKED, 0);
            SendMessageA(g_chk_yaris_al,   BM_SETCHECK, g_yaris_align.load(std::memory_order_relaxed)     ? BST_CHECKED : BST_UNCHECKED, 0);
            SendMessageA(g_chk_yaris_deck, BM_SETCHECK, g_yaris_rear_deck.load(std::memory_order_relaxed) ? BST_CHECKED : BST_UNCHECKED, 0);
            SendMessageA(g_chk_458_al,     BM_SETCHECK, g_458_align.load(std::memory_order_relaxed)       ? BST_CHECKED : BST_UNCHECKED, 0);

            g_canvas_hwnd = CreateWindowA(
                "BinauralCanvas2D", "",
                WS_VISIBLE | WS_CHILD | WS_BORDER,
                20, 68, 470, 468, hwnd, nullptr, nullptr, nullptr
            );

            g_readout_1 = CreateWindowA(
                "STATIC", "", WS_VISIBLE | WS_CHILD | SS_CENTER,
                16, 546, 478, 22, hwnd, nullptr, nullptr, nullptr
            );
            g_readout_2 = CreateWindowA(
                "STATIC", "", WS_VISIBLE | WS_CHILD | SS_CENTER,
                16, 570, 478, 22, hwnd, nullptr, nullptr, nullptr
            );

            if (g_ui_font) {
                for (HWND h : { g_radio_room, g_radio_hall, g_radio_sclass, g_radio_yaris, g_radio_f458,
                                g_btn_reset, g_chk_sclass_al, g_chk_yaris_al, g_chk_yaris_deck,
                                g_chk_458_al, g_btn_458_roof, g_readout_1, g_readout_2 }) {
                    SendMessageA(h, WM_SETFONT, reinterpret_cast<WPARAM>(g_ui_font), TRUE);
                }
            }

            sync_mode_controls();
            update_readout();
            SetTimer(hwnd, kTimerId, 250, nullptr);
            return 0;
        }
        case WM_COMMAND: {
            const int id = LOWORD(wParam);
            if (id == kIdRadioRoom || id == kIdRadioConcert || id == kIdRadioSClass || id == kIdRadioYaris || id == kIdRadioF458) {
                const int new_mode = (id == kIdRadioF458)    ? static_cast<int>(PluginMode::F458)
                                   : (id == kIdRadioYaris)   ? static_cast<int>(PluginMode::Yaris)
                                   : (id == kIdRadioSClass)  ? static_cast<int>(PluginMode::SClass)
                                   : (id == kIdRadioConcert) ? static_cast<int>(PluginMode::Concert)
                                                             : static_cast<int>(PluginMode::Room);
                g_mode.store(new_mode, std::memory_order_relaxed);
                apply_stage_defaults(new_mode);
                g_drag = DragTarget::None;
                sync_mode_controls();
                update_readout();
                if (g_canvas_hwnd) InvalidateRect(g_canvas_hwnd, nullptr, FALSE);
            } else if (id == kIdBtnReset) {
                apply_stage_defaults(g_mode.load(std::memory_order_relaxed));
                update_readout();
                if (g_canvas_hwnd) InvalidateRect(g_canvas_hwnd, nullptr, FALSE);
            } else if (id == kIdChkSClassAlign) {
                g_sclass_align.store(SendMessageA(g_chk_sclass_al, BM_GETCHECK, 0, 0) == BST_CHECKED, std::memory_order_relaxed);
                update_readout();
            } else if (id == kIdChkYarisAlign) {
                g_yaris_align.store(SendMessageA(g_chk_yaris_al, BM_GETCHECK, 0, 0) == BST_CHECKED, std::memory_order_relaxed);
                update_readout();
            } else if (id == kIdChkYarisDeck) {
                g_yaris_rear_deck.store(SendMessageA(g_chk_yaris_deck, BM_GETCHECK, 0, 0) == BST_CHECKED, std::memory_order_relaxed);
                update_readout();
                if (g_canvas_hwnd) InvalidateRect(g_canvas_hwnd, nullptr, FALSE);
            } else if (id == kIdChk458Align) {
                g_458_align.store(SendMessageA(g_chk_458_al, BM_GETCHECK, 0, 0) == BST_CHECKED, std::memory_order_relaxed);
                update_readout();
            } else if (id == kIdBtn458Roof) {
                const bool next_top_down = !g_458_top_down.load(std::memory_order_relaxed);
                g_458_top_down.store(next_top_down, std::memory_order_relaxed);
                sync_mode_controls();
                update_readout();
                if (g_canvas_hwnd) InvalidateRect(g_canvas_hwnd, nullptr, FALSE);
            }
            return 0;
        }
        case WM_TIMER:
            if (wParam == kTimerId) update_readout();
            return 0;
        case WM_CLOSE:
            KillTimer(hwnd, kTimerId);
            DestroyWindow(hwnd);
            return 0;
        case WM_DESTROY:
            if (g_ui_font)   { DeleteObject(g_ui_font);   g_ui_font   = nullptr; }
            if (g_bold_font) { DeleteObject(g_bold_font); g_bold_font = nullptr; }
            g_drag           = DragTarget::None;
            g_config_hwnd    = nullptr;
            g_canvas_hwnd    = nullptr;
            g_radio_room     = nullptr;
            g_radio_hall     = nullptr;
            g_radio_sclass   = nullptr;
            g_radio_yaris    = nullptr;
            g_radio_f458     = nullptr;
            g_btn_reset      = nullptr;
            g_chk_sclass_al  = nullptr;
            g_chk_yaris_al   = nullptr;
            g_chk_yaris_deck = nullptr;
            g_chk_458_al     = nullptr;
            g_btn_458_roof   = nullptr;
            g_readout_1      = nullptr;
            g_readout_2      = nullptr;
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

    WNDCLASSA probe{};
    if (!GetClassInfoA(this_mod->hDllInstance, "BinauralCanvas2D", &probe)) {
        WNDCLASSA cc{};
        cc.lpfnWndProc   = CanvasWndProc;
        cc.hInstance     = this_mod->hDllInstance;
        cc.hCursor       = LoadCursorA(nullptr, IDC_ARROW);
        cc.hbrBackground = nullptr;
        cc.lpszClassName = "BinauralCanvas2D";
        RegisterClassA(&cc);
    }

    const char* class_name = "BinauralStageMultiCarConfigWnd";
    if (!GetClassInfoA(this_mod->hDllInstance, class_name, &probe)) {
        WNDCLASSA wc{};
        wc.lpfnWndProc   = ConfigWndProc;
        wc.hInstance     = this_mod->hDllInstance;
        wc.hCursor       = LoadCursorA(nullptr, IDC_ARROW);
        wc.hbrBackground = reinterpret_cast<HBRUSH>(COLOR_WINDOW + 1);
        wc.lpszClassName = class_name;
        RegisterClassA(&wc);
    }

    g_config_hwnd = CreateWindowA(
        class_name, "3D Spatial Audio (f64) - Room / Concert / S-Class / Yaris / 458",
        WS_OVERLAPPED | WS_CAPTION | WS_SYSMENU | WS_VISIBLE,
        CW_USEDEFAULT, CW_USEDEFAULT, 536, 648,
        this_mod->hwndParent, nullptr, this_mod->hDllInstance, nullptr
    );
}

static int ModifySamples(winampDSPModule* this_mod, short int* samples, int numsamples, int bps, int nch, int srate) {
    (void)this_mod;
    if (!samples || numsamples <= 0 || nch != 2 || srate <= 0) {
        return numsamples;
    }

    if (!g_panner || !g_reflections || !g_sclass || !g_yaris || !g_f458 || !g_limiter || !g_dither_l || !g_dither_r ||
        srate != g_engine_srate || bps != g_engine_bps) {
        init_dsp(srate, bps);
    }

    // Lock-free atomic snapshot once per block
    const int mode_int = g_mode.load(std::memory_order_relaxed);
    const double tgt_sclass = (mode_int == static_cast<int>(PluginMode::SClass)) ? 1.0 : 0.0;
    const double tgt_yaris  = (mode_int == static_cast<int>(PluginMode::Yaris))  ? 1.0 : 0.0;
    const double tgt_f458   = (mode_int == static_cast<int>(PluginMode::F458))   ? 1.0 : 0.0;
    const AcousticMode ac_mode = (mode_int == static_cast<int>(PluginMode::Concert))
        ? AcousticMode::Concert : AcousticMode::Room;
    const StageBounds& b = get_stage_bounds(mode_int);

    g_panner->set_params({
        g_listener_x.load(std::memory_order_relaxed),
        g_listener_y.load(std::memory_order_relaxed),
        g_source_x.load(std::memory_order_relaxed),
        g_source_y.load(std::memory_order_relaxed),
        b.ref_dist,
        kSpeakerSpreadDeg
    });
    g_reflections->set_mode(ac_mode);
    g_sclass->set_config(
        g_sclass_seat.load(std::memory_order_relaxed),
        g_sclass_align.load(std::memory_order_relaxed));
    g_yaris->set_config(
        g_yaris_seat.load(std::memory_order_relaxed),
        g_yaris_align.load(std::memory_order_relaxed),
        g_yaris_rear_deck.load(std::memory_order_relaxed));
    g_f458->set_config(
        g_458_seat.load(std::memory_order_relaxed),
        g_458_align.load(std::memory_order_relaxed),
        g_458_top_down.load(std::memory_order_relaxed));

    auto ramp = [](double cur, double tgt, double step) noexcept -> double {
        if (cur < tgt) return std::min(tgt, cur + step);
        if (cur > tgt) return std::max(tgt, cur - step);
        return cur;
    };

    auto process_one = [tgt_sclass, tgt_yaris, tgt_f458, &ramp](double l, double r) noexcept -> StereoFrame {
        g_mix_sclass = ramp(g_mix_sclass, tgt_sclass, g_mix_step);
        g_mix_yaris  = ramp(g_mix_yaris,  tgt_yaris,  g_mix_step);
        g_mix_f458   = ramp(g_mix_f458,   tgt_f458,   g_mix_step);

        double w_sc = g_mix_sclass;
        double w_yr = g_mix_yaris;
        double w_f4 = g_mix_f458;
        double w_st = std::max(0.0, 1.0 - w_sc - w_yr - w_f4);
        const double inv_sum = 1.0 / std::max(1e-9, w_sc + w_yr + w_f4 + w_st);
        w_sc *= inv_sum;
        w_yr *= inv_sum;
        w_f4 *= inv_sum;
        w_st *= inv_sum;

        double out_l = 0.0;
        double out_r = 0.0;

        if (w_st > 1e-6) {
            const StereoFrame direct = g_panner->process_frame(l, r);
            const StereoFrame wet    = g_reflections->process_wet(l * kWetFeedTrim, r * kWetFeedTrim);
            out_l += (direct.left  + wet.left)  * w_st;
            out_r += (direct.right + wet.right) * w_st;
        }
        if (w_sc > 1e-6) {
            const StereoFrame sc = g_sclass->process_frame(l, r);
            out_l += sc.left  * w_sc;
            out_r += sc.right * w_sc;
        }
        if (w_yr > 1e-6) {
            const StereoFrame yr = g_yaris->process_frame(l, r);
            out_l += yr.left  * w_yr;
            out_r += yr.right * w_yr;
        }
        if (w_f4 > 1e-6) {
            const StereoFrame f4 = g_f458->process_frame(l, r);
            out_l += f4.left  * w_f4;
            out_r += f4.right * w_f4;
        }

        return g_limiter->process(out_l, out_r);
    };

    if (bps == 16) {
        constexpr double kNorm16 = 1.0 / 32768.0;
        for (int i = 0; i < numsamples; ++i) {
            const double l = static_cast<double>(samples[i * 2]) * kNorm16;
            const double r = static_cast<double>(samples[i * 2 + 1]) * kNorm16;
            const StereoFrame out = process_one(l, r);
            samples[i * 2]     = static_cast<short int>(g_dither_l->quantize_sample(out.left));
            samples[i * 2 + 1] = static_cast<short int>(g_dither_r->quantize_sample(out.right));
        }
    } else if (bps == 24) {
        constexpr double kNorm24 = 1.0 / 8388608.0;
        auto* bytes = reinterpret_cast<std::uint8_t*>(samples);
        for (int i = 0; i < numsamples; ++i) {
            std::uint8_t* frame = bytes + (i * 6);
            const double l = static_cast<double>(read_int24(frame)) * kNorm24;
            const double r = static_cast<double>(read_int24(frame + 3)) * kNorm24;
            const StereoFrame out = process_one(l, r);
            write_int24(frame,     g_dither_l->quantize_sample(out.left));
            write_int24(frame + 3, g_dither_r->quantize_sample(out.right));
        }
    } else if (bps == 32) {
        constexpr double kNorm32 = 1.0 / 2147483648.0;
        auto* ibuf = reinterpret_cast<std::int32_t*>(samples);
        for (int i = 0; i < numsamples; ++i) {
            const double l = static_cast<double>(ibuf[i * 2]) * kNorm32;
            const double r = static_cast<double>(ibuf[i * 2 + 1]) * kNorm32;
            const StereoFrame out = process_one(l, r);
            ibuf[i * 2]     = static_cast<std::int32_t>(std::clamp(std::llround(out.left * 2147483648.0), -2147483648LL, 2147483647LL));
            ibuf[i * 2 + 1] = static_cast<std::int32_t>(std::clamp(std::llround(out.right * 2147483648.0), -2147483648LL, 2147483647LL));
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
    g_panner.reset();
    g_reflections.reset();
    g_sclass.reset();
    g_yaris.reset();
    g_f458.reset();
    g_limiter.reset();
    g_dither_l.reset();
    g_dither_r.reset();
}

static winampDSPModule g_module = {
    "3D Stage / S-Class / Yaris / 458 Spider (f64)",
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
    "3D Spatial Stage + Cars f64 DSP",
    getModule
};

extern "C" __declspec(dllexport) winampDSPHeader* winampDSPGetHeader2() {
    return &g_header;
}
