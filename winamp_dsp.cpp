#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>

#include <commctrl.h>

#pragma comment(lib, "comctl32.lib")
#pragma comment(lib, "user32.lib")
#pragma comment(lib, "gdi32.lib")

#include "binaural_panner.h"
#include "room_reflections.h"
#include "tpdf_dither.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdio>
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

// --- Stage Coordinate Specs ---
struct StageBounds {
    double min_x;
    double max_x;
    double min_y;
    double max_y;
    double grid_step;
    double ring_step;
    double ref_dist;
    double default_lis_x;
    double default_lis_y;
    double default_src_x;
    double default_src_y;
};

static constexpr StageBounds kRoomBounds = {
    -3.5, 3.5, -3.0, 4.0, 1.0, 1.0, 1.2, 0.0, -0.6, 0.0, 0.6
};

static constexpr StageBounds kConcertBounds = {
    -10.0, 10.0, -6.0, 14.0, 2.0, 3.0, 3.0, 0.0, -1.0, 0.0, 3.0
};

static inline const StageBounds& get_bounds(int mode) noexcept {
    return (mode == static_cast<int>(AcousticMode::Concert)) ? kConcertBounds : kRoomBounds;
}

// --- Lock-Free Atomic Parameters (UI Thread <-> Audio Thread) ---
static constexpr double kSpeakerSpreadDeg = 35.0;
static constexpr double kLimiterCeiling   = 0.985;
static constexpr double kWetFeedTrim      = 0.7071067811865475244;

static std::atomic<int>    g_mode{static_cast<int>(AcousticMode::Room)};
static std::atomic<double> g_listener_x{kRoomBounds.default_lis_x};
static std::atomic<double> g_listener_y{kRoomBounds.default_lis_y};
static std::atomic<double> g_source_x{kRoomBounds.default_src_x};
static std::atomic<double> g_source_y{kRoomBounds.default_src_y};
static std::atomic<int>    g_current_srate{44100};
static std::atomic<int>    g_current_bps{24};

// --- Audio Thread Engine State ---
static std::unique_ptr<BinauralPanner>   g_panner;
static std::unique_ptr<RoomReflections>  g_reflections;
static std::unique_ptr<LookaheadLimiter> g_limiter;
static std::unique_ptr<TpdfDither>       g_dither_l;
static std::unique_ptr<TpdfDither>       g_dither_r;
static int g_engine_srate = 0;
static int g_engine_bps   = 0;

// --- UI Handles & Drag State ---
static constexpr int kIdRadioRoom    = 2001;
static constexpr int kIdRadioConcert = 2002;
static constexpr int kIdBtnReset     = 2003;
static constexpr UINT_PTR kTimerId   = 3001;

static HWND g_config_hwnd  = nullptr;
static HWND g_canvas_hwnd  = nullptr;
static HWND g_radio_room   = nullptr;
static HWND g_radio_hall   = nullptr;
static HWND g_readout_1    = nullptr;
static HWND g_readout_2    = nullptr;
static HFONT g_ui_font     = nullptr;

enum class DragTarget { None, Source, Listener };
static DragTarget g_drag = DragTarget::None;

// --- Helper: unpack/pack 24-bit little-endian signed int ---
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
    g_limiter     = std::make_unique<LookaheadLimiter>(sr, kLimiterCeiling, 0.005, 0.150);
    g_dither_l    = std::make_unique<TpdfDither>(safe_bps, 0x9E3779B97F4A7C15ULL);
    g_dither_r    = std::make_unique<TpdfDither>(safe_bps, 0xD1B54A32D192ED03ULL);

    const AcousticMode mode = (g_mode.load(std::memory_order_relaxed) == 1)
        ? AcousticMode::Concert : AcousticMode::Room;
    g_reflections->set_mode(mode);
    g_reflections->reset();

    const StageBounds& b = get_bounds(static_cast<int>(mode));
    SpatialParams sp{
        g_listener_x.load(std::memory_order_relaxed),
        g_listener_y.load(std::memory_order_relaxed),
        g_source_x.load(std::memory_order_relaxed),
        g_source_y.load(std::memory_order_relaxed),
        b.ref_dist,
        kSpeakerSpreadDeg
    };
    g_panner->set_params(sp);
    g_panner->reset();

    g_engine_srate = srate;
    g_engine_bps   = bps;
    g_current_srate.store(srate, std::memory_order_relaxed);
    g_current_bps.store(bps, std::memory_order_relaxed);
}

static void apply_mode_defaults(int mode) noexcept {
    const StageBounds& b = get_bounds(mode);
    g_mode.store(mode, std::memory_order_relaxed);
    g_listener_x.store(b.default_lis_x, std::memory_order_relaxed);
    g_listener_y.store(b.default_lis_y, std::memory_order_relaxed);
    g_source_x.store(b.default_src_x, std::memory_order_relaxed);
    g_source_y.store(b.default_src_y, std::memory_order_relaxed);
}

static void update_readout() {
    if (!g_readout_1 || !g_readout_2) return;
    const int mode = g_mode.load(std::memory_order_relaxed);
    const double lx = g_listener_x.load(std::memory_order_relaxed);
    const double ly = g_listener_y.load(std::memory_order_relaxed);
    const double sx = g_source_x.load(std::memory_order_relaxed);
    const double sy = g_source_y.load(std::memory_order_relaxed);

    const double dist = BinauralPanner::compute_distance(lx, ly, sx, sy);
    const double az_rad = BinauralPanner::compute_azimuth_rad(lx, ly, sx, sy);
    const double az_deg = az_rad * (180.0 / std::numbers::pi);
    const double itd_ms = BinauralPanner::compute_itd_sec(az_rad) * 1000.0;

    char line1[160];
    std::snprintf(line1, sizeof(line1),
        "Mode: %s   |   Distance: %.2f m   |   Azimuth: %+.1f deg",
        (mode == 1) ? "Concert (24m x 18m)" : "Room (6m x 5m)",
        dist, az_deg);
    SetWindowTextA(g_readout_1, line1);

    char line2[160];
    std::snprintf(line2, sizeof(line2),
        "ITD: %+.3f ms   |   Stream: %d Hz, %d-bit   |   Drag Listener or Source",
        itd_ms,
        g_current_srate.load(std::memory_order_relaxed),
        g_current_bps.load(std::memory_order_relaxed));
    SetWindowTextA(g_readout_2, line2);
}

// --- Coordinate Conversion for 2D Canvas ---
struct CanvasMap {
    int left, top, size;
    double min_x, max_x, min_y, max_y;

    static CanvasMap make(const RECT& rc, const StageBounds& b) noexcept {
        constexpr int pad = 18;
        const int w = std::max(40, static_cast<int>(rc.right - rc.left) - pad * 2);
        const int h = std::max(40, static_cast<int>(rc.bottom - rc.top) - pad * 2);
        const int s = std::min(w, h);
        return {
            (static_cast<int>(rc.right - rc.left) - s) / 2,
            (static_cast<int>(rc.bottom - rc.top) - s) / 2,
            s,
            b.min_x, b.max_x, b.min_y, b.max_y
        };
    }

    POINT to_px(double wx, double wy) const noexcept {
        const double nx = (wx - min_x) / (max_x - min_x);
        const double ny = (max_y - wy) / (max_y - min_y); // +y is UP on screen
        return {
            left + static_cast<int>(std::lround(nx * size)),
            top  + static_cast<int>(std::lround(ny * size))
        };
    }

    void to_world(int px, int py, double& wx, double& wy) const noexcept {
        const double nx = static_cast<double>(px - left) / static_cast<double>(size);
        const double ny = static_cast<double>(py - top) / static_cast<double>(size);
        wx = std::clamp(min_x + nx * (max_x - min_x), min_x, max_x);
        wy = std::clamp(max_y - ny * (max_y - min_y), min_y, max_y);
    }
};

// --- Double-Buffered GDI 2D Stage Canvas ---
static void paint_canvas(HWND hwnd, HDC target_dc) {
    RECT rc{};
    GetClientRect(hwnd, &rc);
    const int cw = std::max(1, static_cast<int>(rc.right - rc.left));
    const int ch = std::max(1, static_cast<int>(rc.bottom - rc.top));

    HDC hdc = CreateCompatibleDC(target_dc);
    HBITMAP bmp = CreateCompatibleBitmap(target_dc, cw, ch);
    HGDIOBJ old_bmp = SelectObject(hdc, bmp);

    const int mode = g_mode.load(std::memory_order_relaxed);
    const StageBounds& b = get_bounds(mode);
    const CanvasMap map = CanvasMap::make(rc, b);

    // Background fill
    HBRUSH bg_brush = CreateSolidBrush(RGB(18, 22, 30));
    FillRect(hdc, &rc, bg_brush);
    DeleteObject(bg_brush);

    // Grid lines
    HPEN grid_pen = CreatePen(PS_SOLID, 1, RGB(34, 42, 56));
    HGDIOBJ old_pen = SelectObject(hdc, grid_pen);
    for (double x = std::ceil(b.min_x / b.grid_step) * b.grid_step; x <= b.max_x + 1e-6; x += b.grid_step) {
        const POINT p0 = map.to_px(x, b.min_y);
        const POINT p1 = map.to_px(x, b.max_y);
        MoveToEx(hdc, p0.x, p0.y, nullptr);
        LineTo(hdc, p1.x, p1.y);
    }
    for (double y = std::ceil(b.min_y / b.grid_step) * b.grid_step; y <= b.max_y + 1e-6; y += b.grid_step) {
        const POINT p0 = map.to_px(b.min_x, y);
        const POINT p1 = map.to_px(b.max_x, y);
        MoveToEx(hdc, p0.x, p0.y, nullptr);
        LineTo(hdc, p1.x, p1.y);
    }

    // Center axes
    HPEN axis_pen = CreatePen(PS_SOLID, 1, RGB(58, 72, 96));
    SelectObject(hdc, axis_pen);
    {
        const POINT x0 = map.to_px(0.0, b.min_y);
        const POINT x1 = map.to_px(0.0, b.max_y);
        MoveToEx(hdc, x0.x, x0.y, nullptr);
        LineTo(hdc, x1.x, x1.y);
        const POINT y0 = map.to_px(b.min_x, 0.0);
        const POINT y1 = map.to_px(b.max_x, 0.0);
        MoveToEx(hdc, y0.x, y0.y, nullptr);
        LineTo(hdc, y1.x, y1.y);
    }

    // Outer boundary border
    HPEN border_pen = CreatePen(PS_SOLID, 2, mode == 1 ? RGB(105, 92, 160) : RGB(68, 118, 148));
    SelectObject(hdc, border_pen);
    HGDIOBJ old_brush = SelectObject(hdc, GetStockObject(NULL_BRUSH));
    Rectangle(hdc, map.left, map.top, map.left + map.size, map.top + map.size);

    // World coordinates
    const double lx = g_listener_x.load(std::memory_order_relaxed);
    const double ly = g_listener_y.load(std::memory_order_relaxed);
    const double sx = g_source_x.load(std::memory_order_relaxed);
    const double sy = g_source_y.load(std::memory_order_relaxed);

    const POINT pl = map.to_px(lx, ly);
    const POINT ps = map.to_px(sx, sy);

    // Clip decorative rings/rays to the stage box
    SaveDC(hdc);
    IntersectClipRect(hdc, map.left, map.top, map.left + map.size, map.top + map.size);

    // Concentric distance rings centered on Listener
    HPEN ring_pen = CreatePen(PS_DOT, 1, RGB(46, 62, 86));
    SelectObject(hdc, ring_pen);
    const double px_per_m = static_cast<double>(map.size) / (b.max_x - b.min_x);
    for (int k = 1; k <= 5; ++k) {
        const int rad = static_cast<int>(std::lround(k * b.ring_step * px_per_m));
        Ellipse(hdc, pl.x - rad, pl.y - rad, pl.x + rad, pl.y + rad);
    }

    // Virtual stereo Left/Right speaker markers (+/-35 deg around Source anchor)
    const double dist = BinauralPanner::compute_distance(lx, ly, sx, sy);
    const double az   = BinauralPanner::compute_azimuth_rad(lx, ly, sx, sy);
    const double sp_rad = kSpeakerSpreadDeg * (std::numbers::pi / 180.0);
    const double vl_x = lx + dist * std::sin(az - sp_rad);
    const double vl_y = ly + dist * std::cos(az - sp_rad);
    const double vr_x = lx + dist * std::sin(az + sp_rad);
    const double vr_y = ly + dist * std::cos(az + sp_rad);
    const POINT pvl = map.to_px(vl_x, vl_y);
    const POINT pvr = map.to_px(vr_x, vr_y);

    HPEN vspk_pen = CreatePen(PS_DASH, 1, RGB(96, 128, 138));
    SelectObject(hdc, vspk_pen);
    MoveToEx(hdc, pl.x, pl.y, nullptr);
    LineTo(hdc, pvl.x, pvl.y);
    MoveToEx(hdc, pl.x, pl.y, nullptr);
    LineTo(hdc, pvr.x, pvr.y);

    // Main Listener -> Source vector line
    HPEN link_pen = CreatePen(PS_SOLID, 2, RGB(82, 190, 220));
    SelectObject(hdc, link_pen);
    MoveToEx(hdc, pl.x, pl.y, nullptr);
    LineTo(hdc, ps.x, ps.y);

    // Draw small virtual L / R speaker dots
    HBRUSH vspk_brush = CreateSolidBrush(RGB(120, 190, 175));
    HPEN vspk_outline = CreatePen(PS_SOLID, 1, RGB(180, 235, 220));
    SelectObject(hdc, vspk_outline);
    SelectObject(hdc, vspk_brush);
    Ellipse(hdc, pvl.x - 5, pvl.y - 5, pvl.x + 5, pvl.y + 5);
    Ellipse(hdc, pvr.x - 5, pvr.y - 5, pvr.x + 5, pvr.y + 5);

    RestoreDC(hdc, -1);

    // Text setup
    SetBkMode(hdc, TRANSPARENT);
    HFONT old_font = nullptr;
    if (g_ui_font) old_font = static_cast<HFONT>(SelectObject(hdc, g_ui_font));

    // Tiny FRONT (+y) label
    SetTextColor(hdc, RGB(120, 140, 170));
    TextOutA(hdc, map.left + map.size / 2 - 22, map.top + 4, "FRONT (+y)", 10);

    // Draw Listener marker (circle + ear nubs + forward arrow pointing +y)
    const bool drag_lis = (g_drag == DragTarget::Listener);
    HBRUSH lis_brush = CreateSolidBrush(drag_lis ? RGB(120, 210, 255) : RGB(62, 165, 245));
    HPEN lis_pen = CreatePen(PS_SOLID, 2, RGB(210, 240, 255));
    SelectObject(hdc, lis_pen);
    SelectObject(hdc, lis_brush);
    // Ear nubs
    Ellipse(hdc, pl.x - 16, pl.y - 4, pl.x - 10, pl.y + 4);
    Ellipse(hdc, pl.x + 10, pl.y - 4, pl.x + 16, pl.y + 4);
    // Head circle
    Ellipse(hdc, pl.x - 12, pl.y - 12, pl.x + 12, pl.y + 12);
    // Forward arrow triangle pointing +y (up)
    POINT tri[3] = {
        { pl.x,     pl.y - 22 },
        { pl.x - 6, pl.y - 12 },
        { pl.x + 6, pl.y - 12 }
    };
    Polygon(hdc, tri, 3);
    SetTextColor(hdc, RGB(195, 228, 255));
    TextOutA(hdc, pl.x - 24, pl.y + 15, "Listener", 8);

    // Draw Sound Source marker (glow halo + amber core)
    const bool drag_src = (g_drag == DragTarget::Source);
    HBRUSH halo_brush = CreateSolidBrush(drag_src ? RGB(110, 72, 28) : RGB(78, 52, 24));
    HPEN halo_pen = CreatePen(PS_SOLID, 1, RGB(220, 140, 50));
    SelectObject(hdc, halo_pen);
    SelectObject(hdc, halo_brush);
    Ellipse(hdc, ps.x - 18, ps.y - 18, ps.x + 18, ps.y + 18);

    HBRUSH src_brush = CreateSolidBrush(drag_src ? RGB(255, 210, 110) : RGB(255, 162, 58));
    HPEN src_pen = CreatePen(PS_SOLID, 2, RGB(255, 238, 195));
    SelectObject(hdc, src_pen);
    SelectObject(hdc, src_brush);
    Ellipse(hdc, ps.x - 10, ps.y - 10, ps.x + 10, ps.y + 10);

    SetTextColor(hdc, RGB(255, 218, 150));
    TextOutA(hdc, ps.x - 20, ps.y - 34, "Source", 6);

    // Virtual L/R tiny tags
    SetTextColor(hdc, RGB(145, 215, 200));
    TextOutA(hdc, pvl.x - 14, pvl.y - 18, "vL", 2);
    TextOutA(hdc, pvr.x + 4,  pvr.y - 18, "vR", 2);

    // Cleanup GDI objects
    if (old_font) SelectObject(hdc, old_font);
    SelectObject(hdc, old_brush);
    SelectObject(hdc, old_pen);
    DeleteObject(grid_pen);
    DeleteObject(axis_pen);
    DeleteObject(border_pen);
    DeleteObject(ring_pen);
    DeleteObject(vspk_pen);
    DeleteObject(link_pen);
    DeleteObject(vspk_brush);
    DeleteObject(vspk_outline);
    DeleteObject(lis_brush);
    DeleteObject(lis_pen);
    DeleteObject(halo_brush);
    DeleteObject(halo_pen);
    DeleteObject(src_brush);
    DeleteObject(src_pen);

    BitBlt(target_dc, 0, 0, cw, ch, hdc, 0, 0, SRCCOPY);
    SelectObject(hdc, old_bmp);
    DeleteObject(bmp);
    DeleteDC(hdc);
}

static LRESULT CALLBACK CanvasWndProc(HWND hwnd, UINT msg, WPARAM wParam, LPARAM lParam) {
    switch (msg) {
        case WM_ERASEBKGND:
            return 1; // Prevent flicker (double-buffered in WM_PAINT)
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
            const StageBounds& b = get_bounds(g_mode.load(std::memory_order_relaxed));
            const CanvasMap map = CanvasMap::make(rc, b);

            const int mx = static_cast<short>(LOWORD(lParam));
            const int my = static_cast<short>(HIWORD(lParam));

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
                RECT rc{};
                GetClientRect(hwnd, &rc);
                const StageBounds& b = get_bounds(g_mode.load(std::memory_order_relaxed));
                const CanvasMap map = CanvasMap::make(rc, b);

                const int mx = static_cast<short>(LOWORD(lParam));
                const int my = static_cast<short>(HIWORD(lParam));
                double wx = 0.0, wy = 0.0;
                map.to_world(mx, my, wx, wy);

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
            return 0;
        }
        case WM_LBUTTONUP: {
            if (g_drag != DragTarget::None) {
                g_drag = DragTarget::None;
                ReleaseCapture();
                InvalidateRect(hwnd, nullptr, FALSE);
            }
            return 0;
        }
        case WM_CAPTURECHANGED: {
            g_drag = DragTarget::None;
            InvalidateRect(hwnd, nullptr, FALSE);
            return 0;
        }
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

            g_radio_room = CreateWindowA(
                "BUTTON", "Room (6m x 5m)",
                WS_VISIBLE | WS_CHILD | BS_AUTORADIOBUTTON | WS_GROUP,
                20, 14, 150, 24, hwnd, reinterpret_cast<HMENU>(static_cast<INT_PTR>(kIdRadioRoom)),
                nullptr, nullptr
            );
            g_radio_hall = CreateWindowA(
                "BUTTON", "Concert (24m x 18m)",
                WS_VISIBLE | WS_CHILD | BS_AUTORADIOBUTTON,
                180, 14, 180, 24, hwnd, reinterpret_cast<HMENU>(static_cast<INT_PTR>(kIdRadioConcert)),
                nullptr, nullptr
            );
            HWND btn_reset = CreateWindowA(
                "BUTTON", "Reset",
                WS_VISIBLE | WS_CHILD | BS_PUSHBUTTON,
                410, 12, 80, 26, hwnd, reinterpret_cast<HMENU>(static_cast<INT_PTR>(kIdBtnReset)),
                nullptr, nullptr
            );

            const int cur_mode = g_mode.load(std::memory_order_relaxed);
            SendMessageA(cur_mode == 1 ? g_radio_hall : g_radio_room, BM_SETCHECK, BST_CHECKED, 0);

            g_canvas_hwnd = CreateWindowA(
                "BinauralCanvas2D", "",
                WS_VISIBLE | WS_CHILD | WS_BORDER,
                20, 48, 470, 450, hwnd, nullptr, nullptr, nullptr
            );

            g_readout_1 = CreateWindowA(
                "STATIC", "", WS_VISIBLE | WS_CHILD | SS_CENTER,
                16, 510, 478, 22, hwnd, nullptr, nullptr, nullptr
            );
            g_readout_2 = CreateWindowA(
                "STATIC", "", WS_VISIBLE | WS_CHILD | SS_CENTER,
                16, 534, 478, 22, hwnd, nullptr, nullptr, nullptr
            );

            if (g_ui_font) {
                SendMessageA(g_radio_room, WM_SETFONT, reinterpret_cast<WPARAM>(g_ui_font), TRUE);
                SendMessageA(g_radio_hall, WM_SETFONT, reinterpret_cast<WPARAM>(g_ui_font), TRUE);
                SendMessageA(btn_reset,    WM_SETFONT, reinterpret_cast<WPARAM>(g_ui_font), TRUE);
                SendMessageA(g_readout_1,  WM_SETFONT, reinterpret_cast<WPARAM>(g_ui_font), TRUE);
                SendMessageA(g_readout_2,  WM_SETFONT, reinterpret_cast<WPARAM>(g_ui_font), TRUE);
            }

            update_readout();
            SetTimer(hwnd, kTimerId, 250, nullptr);
            return 0;
        }
        case WM_COMMAND: {
            const int id = LOWORD(wParam);
            if (id == kIdRadioRoom) {
                apply_mode_defaults(static_cast<int>(AcousticMode::Room));
                update_readout();
                if (g_canvas_hwnd) InvalidateRect(g_canvas_hwnd, nullptr, FALSE);
            } else if (id == kIdRadioConcert) {
                apply_mode_defaults(static_cast<int>(AcousticMode::Concert));
                update_readout();
                if (g_canvas_hwnd) InvalidateRect(g_canvas_hwnd, nullptr, FALSE);
            } else if (id == kIdBtnReset) {
                apply_mode_defaults(g_mode.load(std::memory_order_relaxed));
                update_readout();
                if (g_canvas_hwnd) InvalidateRect(g_canvas_hwnd, nullptr, FALSE);
            }
            return 0;
        }
        case WM_TIMER: {
            if (wParam == kTimerId) {
                update_readout();
            }
            return 0;
        }
        case WM_CLOSE:
            KillTimer(hwnd, kTimerId);
            DestroyWindow(hwnd);
            return 0;
        case WM_DESTROY:
            if (g_ui_font) {
                DeleteObject(g_ui_font);
                g_ui_font = nullptr;
            }
            g_drag        = DragTarget::None;
            g_config_hwnd = nullptr;
            g_canvas_hwnd = nullptr;
            g_radio_room  = nullptr;
            g_radio_hall  = nullptr;
            g_readout_1   = nullptr;
            g_readout_2   = nullptr;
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
        cc.hCursor       = LoadCursorA(nullptr, IDC_CROSS);
        cc.hbrBackground = nullptr;
        cc.lpszClassName = "BinauralCanvas2D";
        RegisterClassA(&cc);
    }

    const char* class_name = "BinauralStage2DConfigWnd";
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
        class_name, "2D Binaural Stage (f64) - Room / Concert",
        WS_OVERLAPPED | WS_CAPTION | WS_SYSMENU | WS_VISIBLE,
        CW_USEDEFAULT, CW_USEDEFAULT, 526, 610,
        this_mod->hwndParent, nullptr, this_mod->hDllInstance, nullptr
    );
}

static int ModifySamples(winampDSPModule* this_mod, short int* samples, int numsamples, int bps, int nch, int srate) {
    (void)this_mod;
    if (!samples || numsamples <= 0 || nch != 2 || srate <= 0) {
        return numsamples;
    }

    if (!g_panner || !g_reflections || !g_limiter || !g_dither_l || !g_dither_r ||
        srate != g_engine_srate || bps != g_engine_bps) {
        init_dsp(srate, bps);
    }

    // Lock-free atomic snapshot once per audio block
    const int mode_int = g_mode.load(std::memory_order_relaxed);
    const AcousticMode mode = (mode_int == 1) ? AcousticMode::Concert : AcousticMode::Room;
    const StageBounds& b = get_bounds(mode_int);

    SpatialParams sp{
        g_listener_x.load(std::memory_order_relaxed),
        g_listener_y.load(std::memory_order_relaxed),
        g_source_x.load(std::memory_order_relaxed),
        g_source_y.load(std::memory_order_relaxed),
        b.ref_dist,
        kSpeakerSpreadDeg
    };
    g_panner->set_params(sp);
    g_reflections->set_mode(mode);

    auto process_one = [](double l, double r) noexcept -> StereoFrame {
        const StereoFrame direct = g_panner->process_frame(l, r);
        const StereoFrame wet    = g_reflections->process_wet(l * kWetFeedTrim, r * kWetFeedTrim);
        return g_limiter->process(direct.left + wet.left, direct.right + wet.right);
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
    g_limiter.reset();
    g_dither_l.reset();
    g_dither_r.reset();
}

static winampDSPModule g_module = {
    "2D Binaural Room / Concert Stage (f64)",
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
    "Binaural Stage 2D f64 DSP",
    getModule
};

extern "C" __declspec(dllexport) winampDSPHeader* winampDSPGetHeader2() {
    return &g_header;
}
