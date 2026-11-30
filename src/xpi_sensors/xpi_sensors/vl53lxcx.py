"""ST VL53L5CX / VL53L8CX multizone ToF (4x4 or 8x8 zones): geometry and driver setup.

Geometry (ST UM2884, UM3109):
  * 45 x 45 degree square field of view for both sensors.
  * The receiver lens flips the image: zone 0 sees the **top-right** of the scene (as seen
    from the sensor, looking out), zone N*N-1 the bottom-left. Rows go down, columns go
    from right to left.
  * The reported distance is the *perpendicular* distance (the sensor converts the radial
    measurement): a flat wall facing the sensor reads the same in every zone.

The driver is ``circuitpython-vl53lxcx`` (MIT, senseBox), which uploads the ST firmware
(~86 KB, shipped with the package) at start-up and works on Linux through Adafruit Blinka.
"""
import math
import os

import numpy as np

FOV_DEG = 45.0
MODELS = {0x02: 'VL53L5CX', 0x0C: 'VL53L8CX'}
# Target status codes (UM2884 4.4): 5 = valid; 6 and 9 = valid with lower confidence
DEFAULT_VALID_STATUS = (5, 6, 9)
MAX_FREQ = {4: 60, 8: 15}       # Hz per resolution


def zone_grid(values, n, flip_horizontal=False, flip_vertical=False):
    """n x n array in image order (row 0 = top, column 0 = left, seen from the sensor).

    ``values`` is the sensor's zone order (zone 0 = top-right of the scene). The flips are for
    sensors mounted rotated: flip both when the sensor is upside down.
    """
    a = np.asarray(values, dtype=float).reshape(n, n)[:, ::-1]   # columns: right-to-left -> left-to-right
    if flip_horizontal:
        a = a[:, ::-1]
    if flip_vertical:
        a = a[::-1, :]
    return a


def zone_rays(n, fov_deg=FOV_DEG):
    """(left, up) per zone for a 1 m perpendicular distance, in image order (n x n each).

    A zone at perpendicular distance d is the point (x, y, z) = (d, d*left, d*up) in a
    REP-103 sensor frame (x forward, y left, z up).
    """
    t = math.tan(math.radians(fov_deg) / 2.0)
    c = (np.arange(n) + 0.5) * 2.0 / n - 1.0        # zone centres, -1..1, left to right / top to bottom
    left = np.tile(-c * t, (n, 1))                  # image column 0 is the left side: +y
    up = np.tile((-c * t)[:, None], (1, n))         # image row 0 is the top: +z
    return left, up


def depth_grid(distance_mm, status, n, valid_status=DEFAULT_VALID_STATUS, min_range=0.0,
               max_range=math.inf, flip_horizontal=False, flip_vertical=False):
    """Perpendicular depth in metres (image order), NaN where the zone has no valid target."""
    d = zone_grid(distance_mm, n, flip_horizontal, flip_vertical) / 1000.0
    st = zone_grid(status, n, flip_horizontal, flip_vertical)
    ok = np.isin(st, list(valid_status)) & (d >= min_range) & (d <= max_range)
    return np.where(ok, d, np.nan)


def points(depth, fov_deg=FOV_DEG):
    """(n, n, 3) points x, y, z in the sensor frame for a depth grid (NaN where invalid)."""
    left, up = zone_rays(depth.shape[0], fov_deg)
    return np.stack([depth, depth * left, depth * up], axis=-1)


def nearest(pts, min_z=-math.inf, max_z=math.inf):
    """Smallest forward distance (x) among valid points with min_z <= z <= max_z, else inf."""
    x, z = pts[..., 0], pts[..., 2]
    sel = np.isfinite(x) & (z >= min_z) & (z <= max_z)
    return float(x[sel].min()) if sel.any() else math.inf


# --- hardware -----------------------------------------------------------------------------

def _fix_firmware_lookup(lib):
    """circuitpython-vl53lxcx 0.0.5 finds its firmware file only on CircuitPython.

    It strips everything after the last '.' of its own directory (``python3.10`` ->
    ``python3``) and then prepends every sys.path entry to that absolute path, so on CPython
    the .bin next to the module is never found. Look there directly.
    """
    pkg_dir = os.path.dirname(os.path.abspath(lib.__file__))

    def find_file(name, req_size):
        path = os.path.join(pkg_dir, os.path.basename(name))
        if not os.path.isfile(path):
            raise ValueError(f'could not find file: {path}')
        if os.path.getsize(path) != req_size:
            raise ValueError(f'firmware file size incorrect: {path}')
        return path

    lib._find_file = find_file


def open_sensor(i2c, address=0x29, lpn=None, model='auto'):
    """Detect, reset (if LPn is wired) and initialize the sensor (uploads the firmware).

    Returns (driver, model name). Raises RuntimeError with a readable reason.
    """
    import vl53lxcx as lib
    _fix_firmware_lookup(lib)
    tof = lib.VL53L5CX(i2c, addr=address, lpn=lpn)     # the class only sets the I2C access;
    detected = MODELS.get(tof._id)                     # the chip ID picks the firmware
    if model != 'auto' and detected != model:
        raise RuntimeError(f'expected {model}, found {detected or "unknown chip"}')
    if lpn is not None:
        tof.reset()
    status = tof.init()
    if status:
        raise RuntimeError(f'{detected} firmware upload / boot failed (init returned {status})')
    return tof, detected


def configure(tof, resolution, frequency, target_order='closest'):
    import vl53lxcx as lib
    tof.resolution = lib.RESOLUTION_8X8 if resolution == 8 else lib.RESOLUTION_4X4
    tof.ranging_freq = int(frequency)
    tof.target_order = (lib.TARGET_ORDER_CLOSEST if target_order == 'closest'
                        else lib.TARGET_ORDER_STRONGEST)
    tof.ranging_mode = lib.RANGING_MODE_CONTINUOUS
    if not tof.start_ranging({lib.DATA_DISTANCE_MM, lib.DATA_TARGET_STATUS,
                              lib.DATA_SIGNAL_PER_SPAD}):
        raise RuntimeError('start_ranging failed (output size mismatch)')
