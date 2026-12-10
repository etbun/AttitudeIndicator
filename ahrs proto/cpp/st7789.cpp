// st7789.cpp - see st7789.h for the big picture.
#include "st7789.h"
#include "pico/stdlib.h"

// ST7789 command bytes (from the datasheet).
namespace {
constexpr uint8_t SWRESET = 0x01;  // software reset
constexpr uint8_t SLPOUT  = 0x11;  // leave sleep mode
constexpr uint8_t NORON   = 0x13;  // normal display mode
constexpr uint8_t INVON   = 0x21;  // colour inversion on
constexpr uint8_t DISPON  = 0x29;  // display on
constexpr uint8_t CASET   = 0x2A;  // column address set (x range)
constexpr uint8_t RASET   = 0x2B;  // row address set (y range)
constexpr uint8_t RAMWR   = 0x2C;  // start writing pixel data
constexpr uint8_t MADCTL  = 0x36;  // memory access control (rotation/mirroring)
constexpr uint8_t COLMOD  = 0x3A;  // pixel format
}  // namespace

ST7789::ST7789(spi_inst_t* spi, int sck, int mosi, int dc, int cs, int rst, int bl,
               int width, int height, int x_offset, int y_offset)
    : spi_(spi), sck_(sck), mosi_(mosi), dc_(dc), cs_(cs), rst_(rst), bl_(bl),
      width_(width), height_(height), x_off_(x_offset), y_off_(y_offset) {}

// Helper: set up a plain GPIO output pin (skipped if the pin is -1 = unused).
static void make_output(int pin, bool initial) {
    if (pin < 0) return;
    gpio_init(pin);
    gpio_set_dir(pin, GPIO_OUT);
    gpio_put(pin, initial);
}

void ST7789::init(bool invert) {
    // --- SPI hardware ---
    // 62.5 MHz is the fastest the RP2040 does cleanly (half the 125 MHz clock).
    // Drop to ~30 MHz if you see garbage on long jumper wires.
    spi_init(spi_, 62'500'000);
    // Mode 3 (CPOL=1, CPHA=1) works on both CS and no-CS ST7789 boards;
    // mode 0 fails on the no-CS ones.
    spi_set_format(spi_, 8, SPI_CPOL_1, SPI_CPHA_1, SPI_MSB_FIRST);
    gpio_set_function(sck_, GPIO_FUNC_SPI);
    gpio_set_function(mosi_, GPIO_FUNC_SPI);

    // --- Control pins ---
    make_output(dc_, true);   // DC: low = command byte, high = data bytes
    make_output(cs_, true);   // CS: idle high (not selected)
    make_output(rst_, true);
    make_output(bl_, true);   // backlight full on

    // Hardware reset pulse (if the reset pin is wired).
    if (rst_ >= 0) {
        gpio_put(rst_, 0);
        sleep_ms(50);
        gpio_put(rst_, 1);
        sleep_ms(150);
    }

    command(SWRESET);
    sleep_ms(150);                         // datasheet: wait >= 120 ms after reset
    command(SLPOUT);
    sleep_ms(120);                         // ...and after leaving sleep
    const uint8_t colmod = 0x55;           // 0x55 = 16 bits per pixel (RGB565)
    command(COLMOD, &colmod, 1);
    // MADCTL 0x00 = normal orientation. Rotate with 0x60 (90), 0xC0 (180),
    // 0xA0 (270) - and swap width/height + offsets to match.
    const uint8_t madctl = 0x00;
    command(MADCTL, &madctl, 1);
    if (invert) command(INVON);
    command(NORON);
    command(DISPON);
    sleep_ms(20);
}

// Send one command byte, optionally followed by parameter/data bytes.
void ST7789::command(uint8_t cmd, const uint8_t* data, size_t len) {
    if (cs_ >= 0) gpio_put(cs_, 0);        // select the panel
    gpio_put(dc_, 0);                      // the next byte is a COMMAND
    spi_write_blocking(spi_, &cmd, 1);
    if (data && len) {
        gpio_put(dc_, 1);                  // the following bytes are DATA
        spi_write_blocking(spi_, data, len);
    }
    if (cs_ >= 0) gpio_put(cs_, 1);        // deselect
}

// Tell the controller which rectangle the next block of pixels fills.
void ST7789::set_window(int x0, int y0, int x1, int y1) {
    // Many panels are smaller than the controller's 240x320 RAM, so the
    // visible area starts at an offset inside it (e.g. 52,40 for 135x240).
    x0 += x_off_; x1 += x_off_;
    y0 += y_off_; y1 += y_off_;
    // Each coordinate is sent as a 16-bit big-endian number: high byte first.
    uint8_t cols[4] = {uint8_t(x0 >> 8), uint8_t(x0), uint8_t(x1 >> 8), uint8_t(x1)};
    uint8_t rows[4] = {uint8_t(y0 >> 8), uint8_t(y0), uint8_t(y1 >> 8), uint8_t(y1)};
    command(CASET, cols, 4);
    command(RASET, rows, 4);
}

void ST7789::show(const uint16_t* pixels) {
    set_window(0, 0, width_ - 1, height_ - 1);
    // The framebuffer is an array of uint16_t, but SPI sends bytes. Because
    // the pixels were stored byte-swapped, reading the array as raw bytes
    // gives exactly the high-byte-first order the panel wants.
    command(RAMWR, reinterpret_cast<const uint8_t*>(pixels),
            size_t(width_) * height_ * 2);
}
