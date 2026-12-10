// st7789.h - bare-minimum ST7789 TFT driver.
//
// Strategy (same as the MicroPython version): we never draw pixels over SPI
// one at a time. All drawing happens in a RAM framebuffer (see horizon.h),
// and show() sends the whole buffer to the panel in one SPI transfer.
#pragma once
#include <cstdint>
#include "hardware/spi.h"

class ST7789 {
public:
    // Pins for everything the panel needs. Pass -1 for cs/rst/bl if your
    // board doesn't have that pin (lots of 240x240 boards have no CS).
    ST7789(spi_inst_t* spi, int sck, int mosi, int dc, int cs, int rst, int bl,
           int width, int height, int x_offset = 0, int y_offset = 0);

    // Reset and configure the panel. Call once at startup.
    // `invert` = send the INVON command; most IPS ST7789 panels need it,
    // otherwise colours look like a photo negative.
    void init(bool invert = true);

    // Copy a full width*height RGB565 framebuffer to the screen.
    // Pixels must already be byte-swapped (see rgb565() in horizon.h).
    void show(const uint16_t* pixels);

private:
    void command(uint8_t cmd, const uint8_t* data = nullptr, size_t len = 0);
    void set_window(int x0, int y0, int x1, int y1);

    spi_inst_t* spi_;
    int sck_, mosi_, dc_, cs_, rst_, bl_;
    int width_, height_, x_off_, y_off_;
};
