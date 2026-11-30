"""Addressable LED strip outputs for ws2812_driver_node: one show(pixels) for every chip type.

Strip types (``strip_type`` parameter):

* ``ws2812`` — WS2812/WS2812B/WS2811/SK6812 RGB, one data wire, rpi_ws281x (PWM/PCM + DMA).
* ``sk6812_rgbw`` — SK6812 RGBW (a fourth, white LED per pixel), rpi_ws281x.
* ``apa102`` / ``sk9822`` — APA102 / SK9822 "DotStar": data + clock over SPI (spidev). No timing
  constraints, and a 5-bit global brightness per pixel on top of 8-bit color.

``color_order`` is the order in which the chip expects the channels (``GRB`` for most WS2812,
``BGR`` for APA102); '' = the usual order of the type. Effects always produce (r, g, b).

APA102/SK9822 frame: 32 zero bits (start), one 32-bit frame per LED (``111`` + 5-bit brightness,
then the three colors), 32 zero bits (the SK9822 shows the data only after this "reset" frame;
the APA102 ignores it), then at least n/2 more clock edges so the data reaches the last LED.
Those end bits are zeros, not ones: 0xFF... would read as one more full-white LED.
"""
import atexit

DEFAULT_ORDER = {'ws2812': 'GRB', 'sk6812_rgbw': 'GRB', 'apa102': 'BGR', 'sk9822': 'BGR'}
STRIP_TYPES = tuple(DEFAULT_ORDER)
WHITE_MODES = ('extract', 'off')


def check_color_order(order):
    order = order.upper()
    if sorted(order) != ['B', 'G', 'R']:
        raise ValueError(f"color_order must be a permutation of RGB (e.g. GRB, BGR), not '{order}'")
    return order


def to_rgbw(rgb, white_mode='extract'):
    """(r, g, b) -> (r, g, b, w). 'extract' lights the white LED with the grey part of the color."""
    r, g, b = rgb
    if white_mode == 'off':
        return r, g, b, 0
    w = min(r, g, b)
    return r - w, g - w, b - w, w


def reorder(rgb, order):
    """The three channels in the chip's order."""
    channel = {'R': rgb[0], 'G': rgb[1], 'B': rgb[2]}
    return tuple(channel[c] for c in order)


class MockStrip:
    """Keeps the last frame (as (r, g, b) or (r, g, b, w) per pixel)."""

    def __init__(self, count, rgbw=False, white_mode='extract'):
        self.count, self.rgbw, self.white_mode = count, rgbw, white_mode
        self.frame = [(0, 0, 0, 0) if rgbw else (0, 0, 0)] * count
        self.brightness = 255

    def show(self, pixels):
        self.frame = [to_rgbw(p, self.white_mode) if self.rgbw else tuple(p) for p in pixels]

    def set_brightness(self, level):
        self.brightness = level

    def close(self):
        self.show([(0, 0, 0)] * self.count)


class Ws281xStrip:
    """WS2812 / SK6812 (RGB or RGBW) through rpi_ws281x."""

    def __init__(self, count, pin, freq_hz, dma, invert, brightness, channel, order, rgbw,
                 white_mode='extract', lib=None):
        if lib is None:
            import rpi_ws281x as lib
        self.lib, self.rgbw, self.white_mode = lib, rgbw, white_mode
        # rpi_ws281x takes the order as the strip type: WS2811_STRIP_GRB, SK6812_STRIP_GRBW, ...
        strip_type = getattr(lib, f'SK6812_STRIP_{order}W' if rgbw else f'WS2811_STRIP_{order}')
        self.strip = lib.PixelStrip(count, pin, freq_hz, dma, invert, brightness, channel, strip_type)
        try:
            self.strip.begin()
        except Exception:
            discard_strip(self.strip)
            raise
        self.count = count

    def show(self, pixels):
        color = self.lib.Color
        for i, p in enumerate(pixels):
            if self.rgbw:
                r, g, b, w = to_rgbw(p, self.white_mode)
                self.strip.setPixelColor(i, color(r, g, b, w))
            else:
                self.strip.setPixelColor(i, color(*p))
        self.strip.show()

    def set_brightness(self, level):
        self.strip.setBrightness(level)

    def close(self):
        self.show([(0, 0, 0)] * self.count)


class Apa102Strip:
    """APA102 / SK9822 over SPI (MOSI = data, SCLK = clock)."""

    def __init__(self, count, bus, device, speed_hz, order, brightness=255, spi=None):
        if spi is None:
            import spidev
            spi = spidev.SpiDev()
            spi.open(bus, device)
            spi.max_speed_hz = int(speed_hz)
            spi.mode = 0
        self.spi, self.count, self.order = spi, count, order
        self.set_brightness(brightness)
        # 32 zero bits of reset (SK9822 latch) + n/2 bits, rounded up to whole bytes
        self.tail = bytes(4 + (count + 15) // 16)

    def set_brightness(self, level):
        """0..255 mapped to the chip's 5-bit global brightness (31 = full)."""
        level = max(0, min(255, int(level)))
        self.global_brightness = 0 if level == 0 else max(1, round(level * 31 / 255))

    def frame(self, pixels):
        head = 0xE0 | self.global_brightness
        data = bytearray(4)
        for p in pixels:
            data.append(head)
            data.extend(reorder(p, self.order))
        return bytes(data) + self.tail

    def show(self, pixels):
        self.spi.writebytes2(self.frame(pixels))

    def close(self):
        self.show([(0, 0, 0)] * self.count)
        self.spi.close()


def discard_strip(strip):
    """Free a rpi_ws281x PixelStrip whose begin() failed, without crashing the interpreter.

    PixelStrip registers an atexit handler that calls ws2811_fini(). On a strip that was never
    initialized (begin() failed: not a Raspberry Pi, unsupported board, no access to /dev/mem)
    that call segfaults and takes the whole Python process down at exit. Unregister it and free
    only the struct.
    """
    atexit.unregister(strip._cleanup)
    leds, strip._leds, strip._channel = getattr(strip, '_leds', None), None, None
    if leds is not None:
        try:
            import _rpi_ws281x as ws
            ws.delete_ws2811_t(leds)
        except Exception:  # noqa: BLE001 - freeing is best effort, we are failing anyway
            pass
