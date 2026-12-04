"""Battery state from voltage and current: coulomb counting, energy, state of charge.

Sign convention (sensor_msgs/BatteryState): current > 0 charges the battery, < 0 discharges it.

State of charge:
  * with ``capacity_ah`` > 0 — coulomb counting from a start value (``initial_soc``, or estimated
    from the resting voltage), reset to 100 % when a charger has finished (voltage at the full
    level and current tapered below C/20);
  * without a capacity — estimated from the voltage alone (open-circuit-voltage table per
    chemistry, smoothed). Under load the voltage sags, so this reads low while the robot moves.

The OCV tables are typical resting values per cell; real cells differ by a few per cent.
"""
import math

# (volts per cell, state of charge) at rest, ascending
OCV = {
    'lipo': [(3.27, 0.0), (3.61, 0.05), (3.69, 0.10), (3.71, 0.15), (3.73, 0.20), (3.75, 0.25),
             (3.77, 0.30), (3.79, 0.35), (3.80, 0.40), (3.82, 0.45), (3.84, 0.50), (3.85, 0.55),
             (3.87, 0.60), (3.91, 0.65), (3.95, 0.70), (3.98, 0.75), (4.02, 0.80), (4.08, 0.85),
             (4.11, 0.90), (4.15, 0.95), (4.20, 1.0)],
    'lifepo4': [(2.50, 0.0), (3.00, 0.10), (3.20, 0.20), (3.25, 0.30), (3.26, 0.40), (3.27, 0.50),
                (3.28, 0.60), (3.30, 0.70), (3.32, 0.80), (3.35, 0.90), (3.40, 0.95), (3.60, 1.0)],
    'nimh': [(1.00, 0.0), (1.10, 0.10), (1.18, 0.30), (1.22, 0.50), (1.25, 0.70), (1.30, 0.90),
             (1.40, 1.0)],
    # 12 V lead-acid table divided by 6 cells
    'lead_acid': [(1.750, 0.0), (1.918, 0.10), (1.943, 0.20), (1.968, 0.30), (1.993, 0.40),
                  (2.017, 0.50), (2.040, 0.60), (2.062, 0.70), (2.083, 0.80), (2.103, 0.90),
                  (2.122, 1.0)],
}
# the most a cell reads (charging included), for counting cells from the pack voltage
MAX_CELL_V = {'lipo': 4.25, 'lifepo4': 3.65, 'nimh': 1.45, 'lead_acid': 2.45}
TECHNOLOGY = {'lipo': 'LIPO', 'lifepo4': 'LIFE', 'nimh': 'NIMH', 'lead_acid': 'UNKNOWN'}
CHEMISTRIES = tuple(OCV)
IDLE_CURRENT = 0.01            # A: below this the battery is neither charging nor discharging
MAX_GAP = 5.0                  # s: longer gaps between readings are not integrated


def soc_from_voltage(cell_v, chemistry):
    table = OCV[chemistry]
    if cell_v <= table[0][0]:
        return 0.0
    for (v0, s0), (v1, s1) in zip(table, table[1:]):
        if cell_v <= v1:
            return s0 + (s1 - s0) * (cell_v - v0) / (v1 - v0)
    return 1.0


def count_cells(pack_v, chemistry):
    return max(1, math.ceil(pack_v / MAX_CELL_V[chemistry] - 1e-9))


class BatteryEstimator:
    def __init__(self, chemistry='lipo', cells=0, capacity_ah=0.0, initial_soc=-1.0, smoothing=0.1):
        if chemistry not in OCV:
            raise ValueError(f"chemistry must be one of {', '.join(OCV)}, not '{chemistry}'")
        if capacity_ah < 0 or cells < 0 or initial_soc > 1.0:
            raise ValueError('capacity_ah and cell_count must be >= 0, initial_soc <= 1 (-1 = from voltage)')
        self.chemistry, self.cells, self.capacity = chemistry, int(cells), float(capacity_ah)
        self.soc = initial_soc if initial_soc >= 0 else None
        self.alpha = smoothing
        self.energy_wh = 0.0           # drawn from the battery since start (charging subtracts)
        self.charge_ah = 0.0           # likewise in Ah
        self._last = None              # (t, volts, amps)
        self._charged_recently = False

    def voltage_soc(self, volts):
        return soc_from_voltage(volts / self.cells, self.chemistry)

    def update(self, t, volts, amps):
        """t in seconds (monotonic), amps > 0 while charging. Returns the state of charge 0..1."""
        if not self.cells:
            self.cells = count_cells(volts, self.chemistry)
        if self._last is not None:
            t0, v0, i0 = self._last
            dt = t - t0
            if 0 < dt <= MAX_GAP:
                ah = -(i0 + amps) / 2.0 * dt / 3600.0
                self.charge_ah += ah
                self.energy_wh += -(v0 * i0 + volts * amps) / 2.0 * dt / 3600.0
                if self.capacity and self.soc is not None:
                    self.soc = min(1.0, max(0.0, self.soc - ah / self.capacity))
        self._last = (t, volts, amps)

        if self.capacity:
            if self.soc is None:
                self.soc = self.voltage_soc(volts)
            full_v = OCV[self.chemistry][-1][0] * self.cells * 0.99
            if 0 <= amps < self.capacity / 20.0 and volts >= full_v and self._charged_recently:
                self.soc = 1.0                        # the charger has finished
            self._charged_recently = amps > IDLE_CURRENT or (self._charged_recently and amps >= 0)
        else:
            est = self.voltage_soc(volts)
            self.soc = est if self.soc is None else self.soc + self.alpha * (est - self.soc)
        return self.soc

    def remaining_ah(self):
        return self.soc * self.capacity if self.capacity and self.soc is not None else float('nan')

    def set_full(self):
        self.soc = 1.0

    def reset_counters(self):
        self.energy_wh = self.charge_ah = 0.0
