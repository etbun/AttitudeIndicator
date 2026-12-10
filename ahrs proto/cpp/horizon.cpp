// horizon.cpp - drawing primitives + the artificial horizon itself.
#include "horizon.h"
#include <cmath>
#include <cstdlib>

// =============================================================================
// Colours and scale
// =============================================================================
static constexpr uint16_t SKY    = rgb565(40, 120, 220);
static constexpr uint16_t GROUND = rgb565(140, 80, 30);
static constexpr uint16_t WHITE  = rgb565(255, 255, 255);
static constexpr uint16_t YELLOW = rgb565(255, 210, 0);

// How many pixels the horizon moves per degree of pitch.
static constexpr float PX_PER_DEG = 4.0f;

static constexpr float DEG_TO_RAD = 3.14159265f / 180.0f;

// =============================================================================
// Framebuffer primitives
// =============================================================================

void Framebuffer::pixel(int x, int y, uint16_t color) {
    if (x < 0 || y < 0 || x >= w_ || y >= h_) return;  // clip
    px_[y * w_ + x] = color;   // pixels are stored row by row
}

void Framebuffer::fill(uint16_t color) {
    for (int i = 0; i < w_ * h_; ++i) px_[i] = color;
}

void Framebuffer::vline(int x, int y, int length, uint16_t color) {
    if (x < 0 || x >= w_) return;
    // Clip the start and end to the screen once, then a tight loop.
    int y_end = y + length;
    if (y < 0) y = 0;
    if (y_end > h_) y_end = h_;
    for (int yy = y; yy < y_end; ++yy) px_[yy * w_ + x] = color;
}

void Framebuffer::fill_rect(int x, int y, int w, int h, uint16_t color) {
    for (int i = 0; i < w; ++i) vline(x + i, y, h, color);
}

// Bresenham's line algorithm: walk from (x0,y0) to (x1,y1) one pixel at a
// time, using only integer adds. `err` tracks how far the drawn pixels have
// drifted from the true line; whenever it builds up enough, we also step in
// the minor direction.
void Framebuffer::line(int x0, int y0, int x1, int y1, uint16_t color) {
    int dx = std::abs(x1 - x0), sx = x0 < x1 ? 1 : -1;
    int dy = -std::abs(y1 - y0), sy = y0 < y1 ? 1 : -1;
    int err = dx + dy;
    while (true) {
        pixel(x0, y0, color);
        if (x0 == x1 && y0 == y1) break;
        int e2 = 2 * err;
        if (e2 >= dy) { err += dy; x0 += sx; }
        if (e2 <= dx) { err += dx; y0 += sy; }
    }
}

// =============================================================================
// The artificial horizon
// =============================================================================
//
// Geometry, in screen coordinates (x right, y DOWN, origin at screen centre):
//
//   u = (-sin r, -cos r)   unit vector pointing "world up" on screen.
//                          Roll 0 -> (0,-1) = straight up. Banking right tilts
//                          it left, so the world appears to rotate
//                          counter-clockwise - just like a real horizon.
//   v = ( cos r, -sin r)   unit vector running ALONG the horizon.
//
// Height of screen point p above the horizon, in pixels:
//     h(p) = dot(p, u) + pitch * PX_PER_DEG
// Nose-up pitch pushes the horizon down the screen, i.e. adds height to
// every point. h > 0 means sky, h < 0 means ground.

void draw_horizon(Framebuffer& fb, float pitch_deg, float roll_deg) {
    const int W = fb.width(), H = fb.height();
    const int cx = W / 2, cy = H / 2;

    const float r = roll_deg * DEG_TO_RAD;
    const float s = std::sin(r);
    float c = std::cos(r);
    const float P = pitch_deg * PX_PER_DEG;

    // ---- 1. Sky / ground fill, one vertical line per column --------------
    // Solve h = 0 for y in column x:
    //     -s*dx - c*dy + P = 0   ->   dy = (P - s*dx) / c
    // If c > 0 (upright) the sky is ABOVE that y; if c < 0 (upside down)
    // it's BELOW. So: fill the screen with the bottom colour, then draw one
    // vertical line per column in the top colour. That's 240 quick loops
    // instead of testing all 57,600 pixels individually.
    const uint16_t top    = (c >= 0) ? SKY : GROUND;
    const uint16_t bottom = (c >= 0) ? GROUND : SKY;

    // At exactly 90 deg bank, c = 0 and we'd divide by zero. A tiny c just
    // puts the split far off-screen, which gets clamped below - and that's
    // the correct answer (the whole column is one colour).
    if (std::fabs(c) < 1e-4f) c = (c >= 0) ? 1e-4f : -1e-4f;

    fb.fill(bottom);
    for (int x = 0; x < W; ++x) {
        float y_split = cy + (P - s * (x - cx)) / c;
        if (y_split > H) y_split = H;      // clamp before converting to int
        if (y_split > 0) fb.vline(x, 0, int(y_split), top);
    }

    // ---- 2. Horizon line + pitch ladder -----------------------------------
    // The line for "theta degrees above the horizon" is where h = theta*PPD.
    // Its midpoint sits straight up (along u) from the screen centre by
    // (theta - pitch) * PPD pixels, and the line itself runs along v.
    const int ladder[] = {0, -30, -20, -10, 10, 20, 30};
    for (int theta : ladder) {
        float d = (theta - pitch_deg) * PX_PER_DEG;
        float mx = cx + (-s) * d;          // midpoint = centre + u * d
        float my = cy + (-c) * d;

        float half;                        // half the line's length
        if (theta == 0)            half = 400;  // horizon: longer than the screen
        else if (theta % 20 == 0)  half = 30;   // 20, 30... long marks
        else                       half = 18;   // 10s: short marks

        // Endpoints = midpoint -/+ v * half
        fb.line(int(mx - c * half), int(my + s * half),
                int(mx + c * half), int(my - s * half), WHITE);
    }

    // ---- 3. Fixed aircraft symbol -----------------------------------------
    // This never moves - the world moves around it.
    fb.fill_rect(cx - 50, cy - 1, 35, 3, YELLOW);  // left wing
    fb.fill_rect(cx + 15, cy - 1, 35, 3, YELLOW);  // right wing
    fb.fill_rect(cx - 2,  cy - 2, 5, 5, YELLOW);   // centre dot
}
