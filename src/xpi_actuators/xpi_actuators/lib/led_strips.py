"""Addressable LED strip outputs for ws2812_driver_node: one show(pixels) for every chip type.

Strip types (``strip_type`` parameter):

* ``ws2812`` — WS2812/WS2812B/WS2811/SK6812 RGB, one data wire, rpi_ws281x (PWM/PCM + DMA).
* ``sk6812_rgbw`` — SK6812 RGBW (a fourth, white LED per pixel), rpi_ws281x.
* ``apa102`` / ``sk9822`` — APA102 / SK9822 "DotStar": data + clock over SPI (spidev). No timing
  constraints, and a 5-bit global brightness per pixel on top of 8-bit color.
* ``ws2812_spi`` / ``sk6812_rgbw_spi`` — the one-wire chips driven from SPI MOSI (GPIO 10): every
  data bit becomes three SPI bits (``100`` = 0, ``110`` = 1) at 2.4 MHz, i.e. 1.25 us per bit with
  0.42 / 0.83 us high. Works on the Raspberry Pi 5 (rpi_ws281x does not) and without root.

``color_order`` is the order in which the chip expects the channels (``GRB`` for most WS2812,
``BGR`` for APA102); '' = the usual order of the type. Effects always produce (r, g, b).

APA102/SK9822 frame: 32 zero bits (start), one 32-bit frame per LED (``111`` + 5-bit brightness,
then the three colors), 32 zero bits (the SK9822 shows the data only after this "reset" frame;
the APA102 ignores it), then at least n/2 more clock edges so the data reaches the last LED.
Those end bits are zeros, not ones: 0xFF... would read as one more full-white LED.
"""
import atexit

DEFAULT_ORDER = {'ws2812': 'GRB', 'sk6812_rgbw': 'GRB', 'apa102': 'BGR', 'sk9822': 'BGR',
                 'ws2812_spi': 'GRB', 'sk6812_rgbw_spi': 'GRB'}
STRIP_TYPES = tuple(DEFAULT_ORDER)
RGBW_TYPES = ('sk6812_rgbw', 'sk6812_rgbw_spi')
SPI_TYPES = ('apa102', 'sk9822', 'ws2812_spi', 'sk6812_rgbw_spi')
DEFAULT_SPI_SPEED = {'apa102': 4000000, 'sk9822': 4000000, 'ws2812_spi': 2400000,
                     'sk6812_rgbw_spi': 2400000}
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


def _encode_table():
    """byte -> 3 SPI bytes: each data bit as 0b100 (0) or 0b110 (1), most significant bit first."""
    table = []
    for byte in range(256):
        bits = 0
        for i in range(7, -1, -1):
            bits = (bits << 3) | (0b110 if byte >> i & 1 else 0b100)
        table.append(bits.to_bytes(3, 'big'))
    return table


SPI_ENCODE = _encode_table()


def spidev_bufsiz(path='/sys/module/spidev/parameters/bufsiz'):
    """Largest single SPI transfer the kernel allows (4096 bytes unless raised), or None."""
    try:
        with open(path) as f:
            return int(f.read().strip())
    except (OSError, ValueError):
        return None


class Ws2812SpiStrip:
    """WS2812 / SK6812 (RGB or RGBW) from SPI MOSI: the bit timing is made by the SPI clock.

    A frame must leave in one transfer: a pause between chunks would latch half a frame. Its size
    is 3 bytes per data byte plus the reset (>= 280 us low), so 9 bytes per RGB LED: 445 LEDs fit
    into the default spidev buffer of 4096 bytes; larger strips need spidev.bufsiz raised.
    """
    LEAD = 1                      # a zero byte first: MOSI may idle high on some controllers

    def __init__(self, count, bus, device, speed_hz, order, rgbw=False, white_mode='extract',
                 brightness=255, spi=None, bufsiz=None):
        self.count, self.order, self.rgbw, self.white_mode = count, order, rgbw, white_mode
        self.reset = bytes(max(1, int(300e-6 * speed_hz / 8) + 1))      # >= 280 us of zeros
        size = self.frame_size(count, rgbw, speed_hz)
        if bufsiz is not None and size > bufsiz:
            raise ValueError(
                f'{count} LEDs need a {size}-byte SPI transfer, the spidev buffer is {bufsiz} bytes: '
                f'add spidev.bufsiz={1 << (size - 1).bit_length()} to /boot/firmware/cmdline.txt')
        if spi is None:
            import spidev
            spi = spidev.SpiDev()
            spi.open(bus, device)
            spi.max_speed_hz = int(speed_hz)
            spi.mode = 0
        self.spi = spi
        self.set_brightness(brightness)

    @classmethod
    def frame_size(cls, count, rgbw, speed_hz):
        return cls.LEAD + count * (12 if rgbw else 9) + int(300e-6 * speed_hz / 8) + 1

    def set_brightness(self, level):
        self.scale = max(0, min(255, int(level))) / 255.0

    def frame(self, pixels):
        enc, k = SPI_ENCODE, self.scale
        data = bytearray(self.LEAD)
        for p in pixels:
            channels = reorder(p, self.order)
            if self.rgbw:
                w = to_rgbw(p, self.white_mode)
                channels = reorder(w[:3], self.order) + (w[3],)
            for c in channels:
                data += enc[int(c * k)]
        return bytes(data) + self.reset

    def show(self, pixels):
        self.spi.writebytes2(self.frame(pixels))

    def close(self):
        self.show([(0, 0, 0)] * self.count)
        self.spi.close()


def estimate_current_ma(pixels, ma_per_channel=20.0, idle_ma=1.0, brightness=255):
    """Supply current of a frame: each color channel draws ma_per_channel at full value.

    Conservative for RGBW strips (the grey part goes to one white LED instead of three).
    """
    total = sum(sum(p[:3]) for p in pixels)
    return total / 255.0 * ma_per_channel * brightness / 255.0 + idle_ma * len(pixels)


def limit_current(pixels, max_ma, ma_per_channel=20.0, idle_ma=1.0, brightness=255):
    """(pixels dimmed so the estimate stays within max_ma, estimated mA after dimming)."""
    est = estimate_current_ma(pixels, ma_per_channel, idle_ma, brightness)
    if max_ma <= 0 or est <= max_ma:
        return pixels, est
    idle = idle_ma * len(pixels)
    k = max(0.0, (max_ma - idle) / (est - idle)) if est > idle else 0.0
    dimmed = [tuple(int(c * k) for c in p) for p in pixels]
    return dimmed, estimate_current_ma(dimmed, ma_per_channel, idle_ma, brightness)


MATRIX_STARTS = ('top_left', 'top_right', 'bottom_left', 'bottom_right')


class MatrixLayout:
    """Pixel (x, y) of a W x H matrix (x right, y down, (0, 0) top left) -> LED index on the strip.

    start: corner where the data enters. vertical: the strip runs in columns instead of rows.
    serpentine: every second row (column) runs back ("zigzag", the usual 8x8/16x16/8x32 panels).
    """

    def __init__(self, width, height, start='top_left', serpentine=True, vertical=False):
        if width < 1 or height < 1:
            raise ValueError(f'matrix size must be at least 1x1, got {width}x{height}')
        if start not in MATRIX_STARTS:
            raise ValueError(f"matrix_start must be one of {', '.join(MATRIX_STARTS)}, not '{start}'")
        self.width, self.height = width, height
        self.start, self.serpentine, self.vertical = start, serpentine, vertical
        self.map = [self._index(x, y) for y in range(height) for x in range(width)]

    @property
    def count(self):
        return self.width * self.height

    def _index(self, x, y):
        if 'right' in self.start:
            x = self.width - 1 - x
        if 'bottom' in self.start:
            y = self.height - 1 - y
        if self.vertical:
            col, pos, length = x, y, self.height
        else:
            col, pos, length = y, x, self.width
        if self.serpentine and col % 2:
            pos = length - 1 - pos
        return col * length + pos

    def index(self, x, y):
        return self.map[y * self.width + x]

    def to_strip(self, image):
        """image: rows of (r, g, b), height x width -> the strip's pixel list."""
        out = [(0, 0, 0)] * self.count
        for y, row in enumerate(image):
            for x, p in enumerate(row):
                out[self.map[y * self.width + x]] = p
        return out

    def from_strip(self, pixels):
        """The strip's pixels back as rows (to show an effect the right way round)."""
        return [[pixels[self.map[y * self.width + x]] for x in range(self.width)]
                for y in range(self.height)]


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
