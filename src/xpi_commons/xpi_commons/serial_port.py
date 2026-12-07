"""A serial port that comes back after the USB adapter is unplugged and plugged in again.

pyserial keeps a dead file descriptor after a USB-serial adapter disappears: every read then
raises OSError until the node is restarted. ReconnectingSerial wraps ``serial.Serial`` with the
same read / write interface. On an I/O error it closes the port, logs once and reopens it
(every ``retry_period`` seconds) from the next call on; while the port is away reads return
no data (after waiting up to the read timeout, like a read that timed out, so reader threads
do not spin) and writes are dropped. ``on_reconnect(port)`` runs after a reopen, for devices
that must be configured again (frame rate, passive mode), since an unplugged device restarts
with its defaults.

The first open happens in the constructor and raises like ``serial.Serial`` does, so a missing
port at start still stops the node.
"""
import threading
import time

IO_ERRORS = (OSError, ValueError)   # SerialException is an OSError; a closed port raises ValueError (pyserial < 3)


class ReconnectingSerial:
    def __init__(self, port, baudrate=9600, *, logger=None, retry_period=1.0, on_reconnect=None,
                 opener=None, clock=time.monotonic, sleep=time.sleep, **kwargs):
        if opener is None:
            import serial
            opener = serial.Serial
        self.port_name = port
        self.baudrate = baudrate
        self._kwargs = kwargs
        self._opener = opener
        self._logger = logger
        self.retry_period = float(retry_period)
        self.on_reconnect = on_reconnect
        self._clock = clock
        self._sleep = sleep
        self._lock = threading.RLock()
        self._last_attempt = -1e9
        self.reconnects = 0
        self._closed = False
        self._ser = opener(port, baudrate, **kwargs)     # raises: the node stops at start

    # ---- state ----

    @property
    def connected(self):
        return self._ser is not None

    @property
    def is_open(self):
        return self._ser is not None and bool(getattr(self._ser, 'is_open', True))

    @property
    def timeout(self):
        return self._kwargs.get('timeout')

    def _lost(self, err):
        with self._lock:
            ser, self._ser = self._ser, None
            self._last_attempt = self._clock()
        if ser is not None:
            try:
                ser.close()
            except Exception:  # noqa: BLE001 - the device is gone anyway
                pass
            if self._logger is not None:     # one call site per severity: rclpy requires it
                self._logger.warning(f'{self.port_name}: serial port lost ({err}); '
                                     f'reconnecting every {self.retry_period:g} s')

    def _port(self):
        """The open port, reopening it if it is time to try; None while it is away."""
        if self._ser is not None or self._closed:
            return self._ser
        with self._lock:
            if self._ser is not None:
                return self._ser
            now = self._clock()
            if now - self._last_attempt < self.retry_period:
                return None
            self._last_attempt = now
            try:
                ser = self._opener(self.port_name, self.baudrate, **self._kwargs)
            except Exception:  # noqa: BLE001 - still away: try again later
                return None
            self._ser = ser
            self.reconnects += 1
        if self._logger is not None:
            self._logger.info(f'{self.port_name}: serial port reconnected')
        if self.on_reconnect is not None:
            try:
                self.on_reconnect(self)
            except Exception as e:  # noqa: BLE001 - a failed setup is a lost port again
                self._lost(e)
                return None
        return self._ser

    def _idle(self):
        """Wait like a read that timed out, so a reader loop does not spin while the port is away."""
        t = self.timeout
        if t:
            self._sleep(min(float(t), self.retry_period))

    def _call(self, name, *args, default=None, **kwargs):
        ser = self._port()
        if ser is None:
            return default
        try:
            return getattr(ser, name)(*args, **kwargs)
        except IO_ERRORS as e:
            self._lost(e)
            return default

    # ---- the pyserial interface used by the nodes ----

    def read(self, size=1):
        ser = self._port()
        if ser is None:
            self._idle()
            return b''
        try:
            return ser.read(size)
        except IO_ERRORS as e:
            self._lost(e)
            return b''

    def readline(self, *args, **kwargs):
        if self._ser is None and self._port() is None:
            self._idle()
            return b''
        return self._call('readline', *args, default=b'', **kwargs)

    def read_until(self, *args, **kwargs):
        if self._ser is None and self._port() is None:
            self._idle()
            return b''
        return self._call('read_until', *args, default=b'', **kwargs)

    def read_all(self):
        return self._call('read_all', default=b'')

    @property
    def in_waiting(self):
        ser = self._port()
        if ser is None:
            return 0
        try:
            return ser.in_waiting
        except IO_ERRORS as e:
            self._lost(e)
            return 0

    def write(self, data):
        """Bytes written; 0 while the port is away (the data is dropped)."""
        return self._call('write', data, default=0)

    def flush(self):
        return self._call('flush')

    def reset_input_buffer(self):
        return self._call('reset_input_buffer')

    def reset_output_buffer(self):
        return self._call('reset_output_buffer')

    def close(self):
        self._closed = True
        with self._lock:
            ser, self._ser = self._ser, None
        if ser is not None:
            ser.close()

    def __getattr__(self, name):
        # anything else (baudrate changes, fileno, ...) goes to the port while it is there
        if name.startswith('_'):
            raise AttributeError(name)
        ser = self.__dict__.get('_ser')
        if ser is None:
            raise AttributeError(f'{name}: the serial port {self.port_name} is not connected')
        return getattr(ser, name)
