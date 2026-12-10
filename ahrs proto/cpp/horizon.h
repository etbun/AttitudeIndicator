// horizon.h - a tiny framebuffer + the artificial horizon drawing code.
//
// This file deliberately has NO Pico-specific code: it only fills an array of
// pixels in RAM. That keeps the maths easy to read on its own, and means you
// could compile it on a PC to test the drawing.
#pragma once
#include <cstdint>

// Pack 8-bit r,g,b into RGB565 (rrrrrggg gggbbbbb) and byte-swap it.
// Why swap? The ST7789 wants the HIGH byte first on the wire, but the Pico
// stores a uint16_t LOW byte first in memory. Swapping once here means the
// framebuffer bytes are already in panel order and can be sent untouched.
constexpr uint16_t rgb565(uint8_t r, uint8_t g, uint8_t b) {
    uint16_t c = uint16_t(((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3));
    return uint16_t((c << 8) | (c >> 8));
}

// A width x height grid of pixels, plus the few drawing operations we need.
// Every function clips to the screen, so callers can draw partly off-screen.
class Framebuffer {
public:
    Framebuffer(uint16_t* pixels, int width, int height)
        : px_(pixels), w_(width), h_(height) {}

    int width() const { return w_; }
    int height() const { return h_; }
    const uint16_t* data() const { return px_; }

    void pixel(int x, int y, uint16_t color);
    void fill(uint16_t color);
    void vline(int x, int y, int length, uint16_t color);  // vertical line downward
    void fill_rect(int x, int y, int w, int h, uint16_t color);
    void line(int x0, int y0, int x1, int y1, uint16_t color);  // any angle

private:
    uint16_t* px_;
    int w_, h_;
};

// Draw the whole attitude indicator for the given angles (degrees).
// pitch > 0 = nose up, roll > 0 = right wing down.
void draw_horizon(Framebuffer& fb, float pitch_deg, float roll_deg);
