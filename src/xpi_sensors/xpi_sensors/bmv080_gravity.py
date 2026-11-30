"""DFRobot Gravity BMV080 PM sensor (SEN0662): register protocol of the module's firmware.

The Bosch BMV080 itself is only usable through Bosch's closed SDK. On the Gravity module an ESP32
runs that SDK and exposes the results as Modbus-style 16-bit registers, over I2C ("short frames"
with a 0xA5 header, address 0x57 by default) or UART (Modbus RTU, 9600 8N1, slave 0x57).
Register map from DFRobot's MIT-licensed DFRobot_BMV080_Gravity library (register map v4).

Input registers
    0x0000 PID (0x0296)  0x0001 VID (0x3343)  0x0003 register map version
    0x0004 run state     0x0005 status code of the last SDK call
    0x0006..0x000D PM1, PM2.5, PM10, runtime: IEEE float32, high word first (ug/m3, s)
    0x000E flags: b0 obstructed, b1 outside measurement range, b2 data ready, b4 measuring,
                  b6 parameters verified, b9 value invalid
    0x000F sample sequence number
Holding registers
    0x0003 action (1 start, 2 stop, 3 reset)  0x0004 mode (0 continuous, 1 duty cycle)
    0x0005 algorithm (1 fast, 2 balanced, 3 high precision)  0x0006 obstruction detection
    0x0007 vibration filtering  0x0008..0x0009 integration time float32 (s)
    0x000A duty-cycle period (s)

I2C short frame: request  A5 fn reg_hi reg_lo count            (fn 0x03 holding / 0x04 input)
                 response A5 fn 2*count data...
                 write    A5 06 reg_hi reg_lo val_hi val_lo     -> echoed back
                 write n  A5 10 reg_hi reg_lo n 2n data...      -> A5 10 reg n
                 error    A5 fn|0x80 code
The module needs about 30 ms between a request and its response.
"""
import math
import struct
import time

try:
    from smbus2 import i2c_msg
except ImportError:
    i2c_msg = None

ADDRESS = 0x57
PID, VID, REG_MAP_VERSION = 0x0296, 0x3343, 0x0004

FN_READ_HOLDING, FN_READ_INPUT, FN_WRITE, FN_WRITE_MULTI = 0x03, 0x04, 0x06, 0x10
HEADER = 0xA5

IN_PID, IN_RUN_STATE = 0x0000, 0x0004
HOLD_ACTION, HOLD_MODE, HOLD_ALGORITHM = 0x0003, 0x0004, 0x0005
HOLD_OBSTRUCTION, HOLD_VIBRATION, HOLD_INTEGRATION, HOLD_DUTY_PERIOD = 0x0006, 0x0007, 0x0008, 0x000A

ACTION_START, ACTION_STOP = 1, 2
MODES = {'continuous': 0, 'duty_cycle': 1}
ALGORITHMS = {'fast': 1, 'balanced': 2, 'high_precision': 3}
RUN_STATES = {0: 'boot', 1: 'ready', 2: 'measuring', 3: 'measuring (duty cycle)', 4: 'stopped',
              5: 'error'}
RUN_ERROR = 5

FLAG_OBSTRUCTED, FLAG_OUT_OF_RANGE, FLAG_DATA_READY = 0x01, 0x02, 0x04
FLAG_VALUE_INVALID = 0x200

SETTLE = 0.03                # s between an I2C request and its response


def regs_to_float(hi, lo):
    return struct.unpack('>f', struct.pack('>HH', hi & 0xFFFF, lo & 0xFFFF))[0]


def float_to_regs(value):
    hi, lo = struct.unpack('>HH', struct.pack('>f', float(value)))
    return [hi, lo]


def modbus_crc(data):
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
    return crc


class ModuleError(OSError):
    """The module answered with an error code."""


class I2CTransport:
    """Short frames over I2C (bus: smbus2.SMBus, or a test object with send/recv)."""

    def __init__(self, bus, address=ADDRESS, settle=SETTLE):
        self.bus, self.address, self.settle = bus, address, settle

    def _send(self, data):
        if hasattr(self.bus, 'send'):
            self.bus.send(self.address, data)
        else:
            self.bus.i2c_rdwr(i2c_msg.write(self.address, data))

    def _recv(self, n):
        if hasattr(self.bus, 'recv'):
            return list(self.bus.recv(self.address, n))
        msg = i2c_msg.read(self.address, n)
        self.bus.i2c_rdwr(msg)
        return list(msg)

    def _exchange(self, request, n, check):
        last = 'no response'
        for _ in range(3):
            self._send(request)
            time.sleep(self.settle)
            resp = self._recv(n)
            if resp[:2] == [HEADER, request[1] | 0x80]:
                raise ModuleError(f'BMV080 module error {resp[2]} for function 0x{request[1]:02X}')
            if resp and resp[0] == HEADER and check(resp):
                return resp
            last = f'unexpected response {bytes(resp).hex()}'
        raise OSError(f'BMV080 module: {last}')

    def read(self, fn, reg, count):
        req = [HEADER, fn, reg >> 8, reg & 0xFF, count]
        resp = self._exchange(req, 3 + 2 * count, lambda r: r[1] == fn and r[2] == 2 * count)
        return [(resp[3 + 2 * i] << 8) | resp[4 + 2 * i] for i in range(count)]

    def write(self, reg, values):
        if len(values) == 1:
            req = [HEADER, FN_WRITE, reg >> 8, reg & 0xFF, values[0] >> 8, values[0] & 0xFF]
            self._exchange(req, 6, lambda r: r == req)
            return
        req = [HEADER, FN_WRITE_MULTI, reg >> 8, reg & 0xFF, len(values), 2 * len(values)]
        for v in values:
            req += [v >> 8, v & 0xFF]
        self._exchange(req, 6, lambda r: r[1] == FN_WRITE_MULTI and r[2:6] == [reg >> 8, reg & 0xFF,
                                                                              0, len(values)])


class ModbusTransport:
    """Modbus RTU over a pyserial-like port (read(n), write(data), reset_input_buffer())."""

    def __init__(self, port, slave=ADDRESS):
        self.port, self.slave = port, slave

    def _frame(self, body):
        crc = modbus_crc(body)
        return bytes(body + [crc & 0xFF, crc >> 8])

    def _transact(self, body, n):
        self.port.reset_input_buffer()
        self.port.write(self._frame(body))
        head = list(self.port.read(3))
        if len(head) == 3 and head[1] == body[1] | 0x80:
            self.port.read(2)
            raise ModuleError(f'BMV080 module Modbus exception {head[2]} for function 0x{body[1]:02X}')
        resp = head + list(self.port.read(n - 3))
        if len(resp) != n:
            raise OSError(f'BMV080 module: Modbus timeout ({len(resp)} of {n} bytes)')
        if modbus_crc(resp[:-2]) != resp[-2] | (resp[-1] << 8):
            raise OSError('BMV080 module: Modbus CRC error')
        if resp[0] != self.slave or resp[1] != body[1]:
            raise OSError(f'BMV080 module: unexpected Modbus response {bytes(resp).hex()}')
        return resp

    def read(self, fn, reg, count):
        resp = self._transact([self.slave, fn, reg >> 8, reg & 0xFF, 0, count], 5 + 2 * count)
        return [(resp[3 + 2 * i] << 8) | resp[4 + 2 * i] for i in range(count)]

    def write(self, reg, values):
        if len(values) == 1:
            self._transact([self.slave, FN_WRITE, reg >> 8, reg & 0xFF, values[0] >> 8,
                            values[0] & 0xFF], 8)
            return
        body = [self.slave, FN_WRITE_MULTI, reg >> 8, reg & 0xFF, 0, len(values), 2 * len(values)]
        for v in values:
            body += [v >> 8, v & 0xFF]
        self._transact(body, 8)


class BMV080Gravity:
    def __init__(self, transport):
        self.t = transport

    def identify(self):
        """Register map version; raises OSError for a different device."""
        pid, vid, _, version = self.t.read(FN_READ_INPUT, IN_PID, 4)
        if (pid, vid) != (PID, VID):
            raise OSError(f'not a DFRobot BMV080 module: PID 0x{pid:04X}, VID 0x{vid:04X}')
        return version

    def configure(self, mode='continuous', algorithm='balanced', integration_time=10.0,
                  duty_period=30, obstruction_detection=True, vibration_filtering=True):
        if mode not in MODES:
            raise ValueError(f'mode must be one of {sorted(MODES)}, got {mode!r}')
        if algorithm not in ALGORITHMS:
            raise ValueError(f'algorithm must be one of {sorted(ALGORITHMS)}, got {algorithm!r}')
        if not math.isfinite(integration_time) or integration_time <= 0:
            raise ValueError(f'integration_time must be > 0 s, got {integration_time}')
        if mode == 'duty_cycle' and duty_period < integration_time + 2:
            raise ValueError(f'duty_period ({duty_period} s) must be at least integration_time '
                             f'+ 2 s ({integration_time + 2} s)')
        self.stop()
        self.t.write(HOLD_OBSTRUCTION, [int(bool(obstruction_detection))])
        self.t.write(HOLD_VIBRATION, [int(bool(vibration_filtering))])
        self.t.write(HOLD_ALGORITHM, [ALGORITHMS[algorithm]])
        # the firmware checks period >= integration + 2 on each write: period first
        self.t.write(HOLD_DUTY_PERIOD, [max(int(duty_period), int(math.ceil(integration_time)) + 2)])
        self.t.write(HOLD_INTEGRATION, float_to_regs(integration_time))
        self.t.write(HOLD_MODE, [MODES[mode]])

    def start(self, timeout=1.0):
        self.t.write(HOLD_ACTION, [ACTION_START])
        deadline = time.monotonic() + timeout
        while True:
            state, status = self.t.read(FN_READ_INPUT, IN_RUN_STATE, 2)
            if state in (2, 3):
                return
            if state == RUN_ERROR:
                raise ModuleError(f'BMV080 failed to start: status {status}')
            if time.monotonic() > deadline:
                raise OSError(f'BMV080 did not start (run state {RUN_STATES.get(state, state)})')
            time.sleep(0.01)

    def stop(self):
        self.t.write(HOLD_ACTION, [ACTION_STOP])

    def read(self):
        """Dict with pm1, pm2_5, pm10 (ug/m3), runtime, flags, seq, state, status; None if no new sample."""
        r = self.t.read(FN_READ_INPUT, IN_RUN_STATE, 12)
        flags = r[10]
        if not flags & FLAG_DATA_READY:
            return None
        return {
            'state': r[0], 'status': r[1],
            'pm1': regs_to_float(r[2], r[3]), 'pm2_5': regs_to_float(r[4], r[5]),
            'pm10': regs_to_float(r[6], r[7]), 'runtime': regs_to_float(r[8], r[9]),
            'obstructed': bool(flags & FLAG_OBSTRUCTED),
            'out_of_range': bool(flags & FLAG_OUT_OF_RANGE),
            'invalid': bool(flags & FLAG_VALUE_INVALID),
            'seq': r[11],
        }
