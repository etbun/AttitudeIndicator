# st7789.py - bare-minimum ST7789 driver for MicroPython on the Pico.
#
# Strategy: we don't draw pixel-by-pixel over SPI (far too slow). Instead we
# keep a full-screen framebuffer in RAM, draw everything into it with
# MicroPython's built-in `framebuf` module, then blast the whole buffer to
# the panel in one SPI transfer per frame.
#
# 240x240 x 2 bytes/pixel (RGB565) = 115,200 bytes. That fits in the Pico's
# heap, but it's most of it - allocate it once at startup and never again.

import time
import framebuf
from machine import Pin, SPI

# --- ST7789 command bytes (from the datasheet) ------------------------------
_SWRESET = 0x01  # software reset
_SLPOUT = 0x11   # exit sleep mode
_NORON = 0x13    # normal display mode
_INVON = 0x21    # colour inversion on (most IPS ST7789 panels need this)
_DISPON = 0x29   # display on
_CASET = 0x2A    # column address set (x window)
_RASET = 0x2B    # row address set (y window)
_RAMWR = 0x2C    # start writing pixel data into the window
_MADCTL = 0x36   # memory access control (rotation / mirroring / RGB order)
_COLMOD = 0x3A   # pixel format


def color565(r, g, b):
    """Pack 8-bit r,g,b into a 16-bit RGB565 value *as framebuf should store it*.

    RGB565 = rrrrrggg gggbbbbb. The ST7789 wants the high byte first on the
    wire, but framebuf stores 16-bit pixels little-endian (low byte first).
    So we pre-swap the two bytes here; then the raw framebuffer bytes are
    already in the order the panel expects and we can send them untouched.
    """
    c = ((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3)
    return ((c & 0xFF) << 8) | (c >> 8)


class ST7789:
    def __init__(self, spi, dc, cs, rst, bl, width, height, x_off=0, y_off=0,
                 invert=True):
        self.spi = spi
        self.width = width
        self.height = height
        # Many panels are smaller than the controller's 240x320 RAM, so the
        # visible area starts at some offset inside it. 240x240 panels usually
        # need (0, 0); 135x240 panels need something like (52, 40).
        self.x_off = x_off
        self.y_off = y_off

        # Data/Command pin: low = the byte on SPI is a command, high = data.
        self.dc = Pin(dc, Pin.OUT, value=1)
        # Chip select is optional - lots of cheap 240x240 boards have no CS pin.
        self.cs = Pin(cs, Pin.OUT, value=1) if cs is not None else None
        self.rst = Pin(rst, Pin.OUT, value=1) if rst is not None else None
        if bl is not None:
            Pin(bl, Pin.OUT, value=1)  # backlight full on

        # The framebuffer: one bytearray, wrapped so we get line/fill/text etc.
        self.buf = bytearray(width * height * 2)
        self.fb = framebuf.FrameBuffer(self.buf, width, height, framebuf.RGB565)

        self._init_panel(invert)

    # -- low level SPI helpers -----------------------------------------------
    def _cmd(self, c, data=None):
        if self.cs:
            self.cs(0)
        self.dc(0)                  # command mode
        self.spi.write(bytes([c]))
        if data is not None:
            self.dc(1)              # data mode for the parameters
            self.spi.write(data)
        if self.cs:
            self.cs(1)

    def _init_panel(self, invert):
        # Hardware reset pulse, if the reset pin is wired.
        if self.rst:
            self.rst(0)
            time.sleep_ms(50)
            self.rst(1)
            time.sleep_ms(150)
        self._cmd(_SWRESET)
        time.sleep_ms(150)          # datasheet: wait >=120ms after reset
        self._cmd(_SLPOUT)
        time.sleep_ms(120)          # ...and after leaving sleep
        self._cmd(_COLMOD, b"\x55")  # 0x55 = 16 bits per pixel (RGB565)
        # MADCTL 0x00 = normal orientation, RGB order. Change this to rotate:
        # 0x60 = 90deg, 0xC0 = 180deg, 0xA0 = 270deg (swap w/h + offsets too).
        self._cmd(_MADCTL, b"\x00")
        if invert:
            self._cmd(_INVON)       # if colours look like a photo negative, flip `invert`
        self._cmd(_NORON)
        self._cmd(_DISPON)
        time.sleep_ms(20)

    def _set_window(self, x0, y0, x1, y1):
        # Tell the controller which rectangle the following pixel data fills.
        x0 += self.x_off
        x1 += self.x_off
        y0 += self.y_off
        y1 += self.y_off
        self._cmd(_CASET, bytes([x0 >> 8, x0 & 0xFF, x1 >> 8, x1 & 0xFF]))
        self._cmd(_RASET, bytes([y0 >> 8, y0 & 0xFF, y1 >> 8, y1 & 0xFF]))

    def show(self):
        """Push the whole framebuffer to the screen (one big SPI write)."""
        self._set_window(0, 0, self.width - 1, self.height - 1)
        self._cmd(_RAMWR, self.buf)


def make_display(sck, mosi, dc, cs, rst, bl, width, height, x_off, y_off):
    # GP18 = SPI0 SCK and GP19 = SPI0 TX (MOSI), so this is hardware SPI0.
    # Speed: MicroPython clocks the SPI block from 48 MHz, so asking for
    # 62.5 MHz silently gives 24 MHz, the fastest it can do. That worked on
    # breadboard jumpers here but looked borderline; if the screen goes black
    # or glitchy, use 12_000_000 (the next step down). Mode 3 (polarity=1, phase=1) works
    # on both CS and no-CS ST7789 boards, whereas mode 0 fails on the no-CS ones.
    spi = SPI(0, baudrate=62_500_000, polarity=1, phase=1,
              sck=Pin(sck), mosi=Pin(mosi))
    return ST7789(spi, dc, cs, rst, bl, width, height, x_off, y_off)
