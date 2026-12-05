"""xpi_doctor: knowledge base, probe rules, protocol matchers, serial listening, AI loop, CLI."""
import json
import os
import re

import pytest

from xpi_tools.doctor import ai, checks, cli, i2c, kb, protocols, serial_probe

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def launch_exists(pkg, name):
    return os.path.exists(os.path.join(REPO, 'src', pkg, 'launch', f'{name}.launch.py'))


def node_exists(pkg, exe):
    with open(os.path.join(REPO, 'src', pkg, 'setup.py')) as f:
        return re.search(rf"'{exe}\s*=", f.read()) is not None


# ---------- knowledge base ----------

def test_every_block_in_the_kb_has_a_launch_file():
    blocks = [d.block for d in kb.I2C_DEVICES if d.block] + [b for _, b in kb.ONE_WIRE.values() if b]
    blocks += list(kb.PORT_ARGS) + [tuple(k.split('/')) for k in ai.block_catalogue()]
    missing = sorted({f'{p}/{n}' for p, n in blocks if not launch_exists(p, n)})
    assert missing == []


def test_run_only_commands_name_real_nodes():
    for name, cmd in kb.RUN_ONLY.items():
        _, _, pkg, exe = cmd.split()
        assert node_exists(pkg, exe), cmd
        assert any(d.name == name and not d.block for d in kb.I2C_DEVICES), name


def test_every_device_can_be_started_or_says_why_not():
    for d in kb.I2C_DEVICES:
        assert kb.start_command(d) or 'No block' in d.note or 'block' in d.note.lower() or \
            d.name in ('BMP280', 'HMC5883L', 'INA226', 'MPU-6500', 'VL53L0X'), d.name


def test_port_arguments_exist_in_the_launch_files():
    for (pkg, launch), (arg, param) in kb.PORT_ARGS.items():
        with open(os.path.join(REPO, 'src', pkg, 'launch', f'{launch}.launch.py')) as f:
            text = f.read()
        if arg:
            assert f"DeclareLaunchArgument('{arg}'" in text, (launch, arg)
        else:
            assert f"'{param}'" in text, (launch, param)


def test_kb_addresses_and_probes_are_sane():
    for d in kb.I2C_DEVICES:
        assert d.addresses and all(0x03 <= a <= 0x7F for a in d.addresses), d.name
        for p in d.probes:
            assert p.kind in ('reg', 'cmd', 'read')
            assert 1 <= p.length <= 32 and p.what
            if p.reg16 or p.kind == 'cmd':
                assert p.reg <= 0xFFFF
            elif p.kind == 'reg':
                assert p.reg <= 0xFF, d.name


# ---------- I2C probing ----------

class FakeBus:
    """Devices: address -> {register: bytes, 'read': bytes, ('cmd', c): bytes}. Records writes."""

    def __init__(self, devices):
        self.devices = devices
        self.writes = []

    def present(self, addr):
        return addr in self.devices

    def read(self, addr, n):
        d = self.devices.get(addr)
        if d is None or 'read' not in d:
            raise OSError('nack')
        return d['read'][:n]

    def read_reg(self, addr, reg, n, reg16=False):
        self.writes.append((addr, reg))
        d = self.devices.get(addr)
        if d is None or reg not in d:
            raise OSError('nack')
        return d[reg][:n]

    def command(self, addr, cmd, n):
        self.writes.append((addr, cmd))
        d = self.devices.get(addr)
        if d is None or ('cmd', cmd) not in d:
            raise OSError('nack')
        return d[('cmd', cmd)][:n]


def with_crc(*words):
    out = b''
    for w in words:
        b = w.to_bytes(2, 'big')
        out += b + bytes([i2c.sensirion_crc(b)])
    return out


@pytest.mark.parametrize('addr, regs, name', [
    (0x76, {0xD0: b'\x60'}, 'BME280'),
    (0x76, {0xD0: b'\x58'}, 'BMP280'),
    (0x77, {0xD0: b'\x61'}, 'BME680 / BME688'),
    (0x68, {0x75: b'\x68'}, 'MPU-6050'),
    (0x68, {0x75: b'\x71'}, 'MPU-9250 / MPU-9255'),
    (0x68, {0x00: b'\x00\x00\x43\x00'}, 'BMI323'),
    (0x29, {0x010F: b'\xea\xcc'}, 'VL53L1X'),
    (0x29, {0xB2: b'\x50'}, 'TSL2591'),
    (0x29, {0x92: b'\x44'}, 'TCS34725'),
    (0x39, {0x92: b'\xab'}, 'APDS-9960'),
    (0x39, {0x92: b'\x25'}, 'AS7341'),
    (0x40, {0xFE: b'\x54\x49', 0xFF: b'\x10\x50'}, 'HDC1080'),
    (0x40, {0xFE: b'\x54\x49', 0xFF: b'\x22\x60'}, 'INA226'),
    (0x44, {0x7E: b'\x54\x49', 0x7F: b'\x30\x01'}, 'OPT3001'),
    (0x44, {('cmd', 0xF32D): with_crc(0x8010)}, 'SHT3x / SHT4x'),
    (0x36, {0x08: b'\x00\x12'}, 'MAX17048 / MAX17049'),
    (0x10, {0x07: b'\x81\xc4'}, 'VEML7700'),
    (0x53, {0x06: b'\xb2'}, 'LTR-390'),
    (0x53, {0x00: b'\xe5'}, 'ADXL345'),
    (0x5A, {0x20: b'\x81'}, 'CCS811'),
    (0x0D, {0x0D: b'\xff'}, 'QMC5883L'),
])
def test_identifies_by_id_registers(addr, regs, name):
    f = i2c.identify(FakeBus({addr: regs}), addr)
    assert f.verdict == 'identified' and f.candidates[0].device.name == name


def test_a_wrong_id_rules_a_chip_out():
    f = i2c.identify(FakeBus({0x76: {0xD0: b'\x58'}}), 0x76)
    names = [c.device.name for c in f.candidates]
    assert names[0] == 'BMP280' and names.index('BME280') > 0
    bme = next(c for c in f.candidates if c.device.name == 'BME280')
    assert bme.score < 0


def test_a_bad_sensirion_crc_is_not_a_sensirion_chip():
    bad = with_crc(0x8010)[:2] + b'\x00'
    f = i2c.identify(FakeBus({0x44: {('cmd', 0xF32D): bad}}), 0x44)
    assert f.candidates[0].device.name != 'SHT3x / SHT4x'


def test_no_answer_leaves_all_candidates_possible():
    f = i2c.identify(FakeBus({0x40: {}}), 0x40)
    assert f.verdict == 'possible' and len(f.candidates) == len(kb.candidates(0x40))


def test_nothing_is_written_where_a_chip_acts_on_writes():
    # a PCF8574 LCD backpack at 0x27: a pointer write would drive its pins
    bus = FakeBus({0x27: {'read': b'\xff', 0x00: b'\xff', 0x01: b'\xff'}})
    f = i2c.identify(bus, 0x27)
    assert bus.writes == [] and f.skipped_writes
    deep = FakeBus({0x27: {'read': b'\xff', 0x00: b'\xff', 0x01: b'\xff'}})
    i2c.identify(deep, 0x27, deep=True)
    assert deep.writes


def test_a_sensitive_chip_ruled_out_by_a_plain_read_allows_probing():
    # 0x62: no answer to a plain read, so no MCP4725 -> the SCD4x serial command may be sent
    bus = FakeBus({0x62: {('cmd', 0x3682): with_crc(0x1234, 0x5678, 0x9ABC)}})
    f = i2c.identify(bus, 0x62)
    assert bus.writes[0] == (0x62, 0x3682)                 # after the plain read ruled out the DAC
    assert f.candidates[0].device.name == 'SCD40 / SCD41' and not f.skipped_writes
    # an MCP4725 answers the plain read: no command is sent to it
    dac = FakeBus({0x62: {'read': b'\xc0\x80\x00\x08\x00'}})
    f = i2c.identify(dac, 0x62)
    assert dac.writes == [] and f.skipped_writes


def test_scan_and_ai_read_rules():
    bus = FakeBus({0x27: {}, 0x76: {}})
    assert i2c.scan(bus) == [0x27, 0x76]
    assert i2c.may_read(0x76, {0x27, 0x76}, False)
    assert not i2c.may_read(0x27, {0x27, 0x76}, False) and i2c.may_read(0x27, {0x27}, True)
    assert not i2c.may_read(0x40, {0x27, 0x76}, True)        # nothing there


# ---------- protocols ----------

def nmea_sentence(body):
    x = 0
    for c in body.encode():
        x ^= c
    return f'${body}*{x:02X}\r\n'.encode()


def tf_frame(dist):
    f = bytes([0x59, 0x59, dist & 0xFF, dist >> 8, 0x10, 0x02, 0x00, 0x09])
    return f + bytes([sum(f) & 0xFF])


def ld19_packet():
    body = bytes([0x54, 0x2C]) + (3600).to_bytes(2, 'little') + bytes(40) + bytes(2)
    return body + bytes([protocols.crc8(body, 0x4D)])


def ubx_frame(cls, mid, payload=b''):
    body = bytes([cls, mid]) + len(payload).to_bytes(2, 'little') + payload
    return b'\xb5\x62' + body + protocols.fletcher8(body)


def crsf_frame(ftype, payload):
    body = bytes([ftype]) + payload
    return bytes([0xC8, len(body) + 1]) + body + bytes([protocols.crc8(body, 0xD5)])


def pms_frame():
    body = b'\x42\x4d\x00\x1c' + bytes([0, 5] * 13)
    return body + (sum(body) & 0xFFFF).to_bytes(2, 'big')


def ld2450_frame():
    return b'\xaa\xff\x03\x00' + bytes(24) + b'\x55\xcc'


def tinyframe(ftype, data):
    head = b'\x01' + (7).to_bytes(2, 'big') + len(data).to_bytes(2, 'big') + ftype.to_bytes(2, 'big')
    head += bytes([(~protocols.xor8(head)) & 0xFF])
    return head + data + bytes([(~protocols.xor8(data)) & 0xFF if data else 0xFF])


def rtcm_frame(msg_type):
    payload = bytes([msg_type >> 4, (msg_type & 0xF) << 4]) + bytes(10)
    head = bytes([0xD3, (len(payload) >> 8) & 0x03, len(payload) & 0xFF])
    return head + payload + protocols.crc24q(head + payload).to_bytes(3, 'big')


@pytest.mark.parametrize('data, protocol, launch', [
    (b'noise' + nmea_sentence('GNGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,')
     + nmea_sentence('GNRMC,123519,A,4807.038,N,01131.000,E,022.4,084.4,230394,003.1,W'), 'NMEA 0183', 'gps'),
    (b'\x00' + ubx_frame(0x01, 0x07, bytes(92)) * 3, 'u-blox UBX', 'gps_rtk'),
    (rtcm_frame(1005) + rtcm_frame(1077), 'RTCM 3', 'gps_rtk'),
    (b'\x13' + ld19_packet() * 4, 'LDROBOT LiDAR', 'ld19'),
    (b'\x01\x02' + b''.join(tf_frame(d) for d in range(100, 106)), 'Benewake TF', 'tf_lidar'),
    (pms_frame() * 2, 'Plantower', 'pms5003'),
    (ld2450_frame() * 3, 'Hi-Link LD2450', 'mmwave_radar'),
    (tinyframe(0x0A04, bytes(24)) + tinyframe(0x0A04, bytes(4)), 'TinyFrame (Hi-Link)', 'mmwave_radar'),
    (crsf_frame(0x16, bytes(22)) * 3, 'CRSF', 'crsf'),
    ((b'\x0f' + bytes(23) + b'\x00') * 5, 'SBUS', 'sbus'),
    (b'\x94\xc3\x00\x05hello' * 2, 'Meshtastic', 'meshtastic_swarm'),
    (b'\x7e\x00\x00\x18\x00\x80\x00\x00\x00\x00\x01\x10\x00XRCE\x01\x00', 'micro-ROS (XRCE-DDS)', 'rover_mcu'),
    (b'AT+CSQ\r\r\n+CSQ: 18,99\r\n\r\nOK\r\n', 'AT commands', 'lte_modem'),
    (b'AT+RX\r\nOK+B9600\r\nOK+RC001\r\n', 'AT commands', 'hc12'),
])
def test_protocols_are_recognised(data, protocol, launch):
    found = protocols.identify(data)
    assert found and found[0].protocol == protocol and found[0].block[1] == launch


def test_noise_and_bad_checksums_match_nothing():
    import random
    rnd = random.Random(7)
    noise = bytes(rnd.randrange(256) for _ in range(4000))
    assert [m for m in protocols.identify(noise) if m.confidence >= 0.6] == []
    broken = bytearray(b''.join(tf_frame(d) for d in range(100, 106)))
    for i in range(8, len(broken), 9):
        broken[i] ^= 0x55
    assert protocols.benewake(bytes(broken)) is None


def test_describe_bytes_finds_the_frame_period():
    info = protocols.describe_bytes(b'\x01\x02' + b''.join(
        b'\xa5\x5a' + bytes([i, 3, 4, 5]) for i in range(12)))
    assert info['repeating'][0]['bytes'] == 'a5 5a' and info['repeating'][0]['period'] == 6
    assert protocols.describe_bytes(b'hello world\r\n')['text'].startswith('hello')


def test_parse_bytes_forms():
    assert protocols.parse_bytes('59 59 0a') == b'\x59\x59\x0a'
    assert protocols.parse_bytes('0x59,0x59') == b'\x59\x59'
    assert protocols.parse_bytes('5959') == b'\x59\x59'
    assert protocols.parse_bytes('"OK\\r\\n"') == b'OK\r\n'


# ---------- serial ----------

class FakePort:
    def __init__(self, data):
        self.data, self.closed = data, False

    def read(self, n):
        out, self.data = self.data[:n], self.data[n:]
        return out

    def close(self):
        self.closed = True


def test_probe_port_finds_the_baud_and_stops(monkeypatch):
    monkeypatch.setattr(serial_probe, 'users_of', lambda p: [])
    monkeypatch.setattr(serial_probe, 'usb_info', lambda p: None)
    opened = []

    def opener(port, baud, parity, stop):
        opened.append(baud)
        return FakePort(b''.join(tf_frame(d) for d in range(50)) if baud == 115200 else b'')
    rep = serial_probe.probe_port('/dev/ttyUSB0', seconds=0.05, opener=opener)
    assert rep.baud == 115200 and rep.matches[0].protocol == 'Benewake TF' and opened == [115200]
    d = rep.as_dict()
    assert d['matches'][0]['start'] == 'ros2 launch xpi_sensors tf_lidar.launch.py port:=/dev/ttyUSB0'


def test_a_busy_port_is_not_read(monkeypatch):
    monkeypatch.setattr(serial_probe, 'users_of', lambda p: ['gps_node (123)'])
    monkeypatch.setattr(serial_probe, 'usb_info', lambda p: None)
    rep = serial_probe.probe_port('/dev/ttyAMA0', opener=lambda *a: pytest.fail('opened'))
    assert 'in use by gps_node (123)' in rep.error


def test_unknown_bytes_are_kept_for_the_ai(monkeypatch):
    monkeypatch.setattr(serial_probe, 'users_of', lambda p: [])
    monkeypatch.setattr(serial_probe, 'usb_info', lambda p: None)
    frames = b''.join(b'\xa5\x5a' + bytes([i, 1, 2, 3]) for i in range(40))
    rep = serial_probe.probe_port('/dev/ttyS0', bauds=((9600, 'N', 1),), seconds=0.05,
                                  opener=lambda *a: FakePort(frames))
    assert not rep.matches and rep.samples[9600] == frames
    assert rep.as_dict()['samples']['9600']['repeating'][0]['period'] == 6


def test_listen_never_toggles_dtr(monkeypatch):
    import types
    created = []

    class Serial:
        def __init__(self):
            created.append(self)

        def open(self):
            assert self.dtr is False and self.rts is False      # set before open
            self.opened = True

        def read(self, n):
            return b''

        def close(self):
            pass
    monkeypatch.setitem(__import__('sys').modules, 'serial', types.SimpleNamespace(Serial=Serial))
    serial_probe.listen('/dev/ttyUSB0', 115200, seconds=0.01)
    assert created[0].opened


def test_usb_info_from_sysfs(tmp_path):
    dev = tmp_path / 'devices' / 'usb1' / '1-1'
    (dev / '1-1:1.0' / 'ttyUSB0').mkdir(parents=True)
    (dev / 'idVendor').write_text('10c4\n')
    (dev / 'idProduct').write_text('ea60\n')
    (dev / 'product').write_text('CP2102 USB to UART\n')
    cls = tmp_path / 'class'
    (cls / 'ttyUSB0').mkdir(parents=True)
    os.symlink(dev / '1-1:1.0' / 'ttyUSB0', cls / 'ttyUSB0' / 'device')
    info = serial_probe.usb_info('/dev/ttyUSB0', sys_root=str(cls))
    assert info['id'] == '10c4:ea60' and 'CP210x' in info['known_as']


# ---------- system checks ----------

def test_checks_on_a_fake_pi(tmp_path):
    root = str(tmp_path)
    for p in ('proc/device-tree', 'dev', 'boot/firmware'):
        (tmp_path / p).mkdir(parents=True)
    (tmp_path / 'proc/device-tree/model').write_text('Raspberry Pi 5 Model B Rev 1.0\x00')
    (tmp_path / 'proc/cmdline').write_text('console=serial0,115200 console=tty1 root=/dev/sda2')
    (tmp_path / 'boot/firmware/config.txt').write_text('dtparam=i2c_arm=on\n#dtparam=spi=on\n'
                                                       'dtoverlay=i2c-rtc,ds3231\n')
    for n in ('i2c-1', 'gpiochip0', 'ttyAMA0'):
        (tmp_path / 'dev' / n).write_text('')
    got = {c.name: c for c in [checks.board(root)] + checks.device_nodes(root)}
    assert got['board'].detail.startswith('Raspberry Pi 5')
    assert got['I2C'].status == 'ok' and got['GPIO'].status == 'ok'
    assert got['SPI'].status == 'warn' and 'dtparam=spi=on (in /boot/firmware/config.txt)' in got['SPI'].hint
    assert got['UART'].status == 'warn' and 'console' in got['UART'].detail
    assert got['overlays'].detail == 'i2c-rtc,ds3231'


def test_checks_without_buses(tmp_path):
    (tmp_path / '.dockerenv').write_text('')
    got = {c.name: c for c in checks.device_nodes(str(tmp_path), container=True)}
    assert got['I2C'].status == 'fail' and '--device /dev/i2c-1' in got['I2C'].hint


def test_one_wire_and_ros_checks(tmp_path):
    (tmp_path / 'sys/bus/w1/devices/28-0316a2795bff').mkdir(parents=True)
    w = checks.one_wire(str(tmp_path))
    assert w[0]['device'].startswith('DS18B20') and 'ds18b20.launch.py' in w[0]['start']
    assert checks.ros({}).status == 'warn'
    assert checks.ros({'ROS_DISTRO': 'humble', 'AMENT_PREFIX_PATH': '/ws/install/xpi_sensors'}).status == 'ok'
    assert checks.python_modules(lambda m: None).status == 'warn'


# ---------- AI step ----------

class ScriptedLLM:
    """Answers with the given (text, tool call) pairs and keeps the prompts."""

    def __init__(self, *answers):
        self.answers, self.prompts, self.tools = list(answers), [], []

    def generate(self, prompt, tools=None, **kw):
        self.prompts.append(prompt)
        self.tools.append([t['function']['name'] for t in tools or []])
        return self.answers.pop(0)


def test_ai_reads_a_register_then_reports():
    bus = FakeBus({0x40: {0xFE: b'\x54\x49', 0xFF: b'\x22\x60'}})
    llm = ScriptedLLM(
        ('', {'name': 'read_i2c', 'arguments': {'address': 0x40, 'register': 0xFF, 'length': 2,
                                                 'why': 'die ID'}}),
        ('', {'name': 'report', 'arguments': {'device': 'INA226', 'block': '', 'confidence': 0.9,
                                               'reasoning': 'die ID 0x2260'}}))
    found = i2c.Found(1, 0x40, [i2c.Candidate(d) for d in kb.candidates(0x40)])
    out = cli.ai_for_address(llm, found, bus, [0x40])
    assert out['device'] == 'INA226' and out['confidence'] == 0.9
    assert out['reads'] == ['read_i2c(0x40, reg 0xff, 2 bytes) -> 22 60']
    assert 'read_i2c(0x40, reg 0xff, 2 bytes) -> 22 60' in llm.prompts[1]
    assert llm.tools[0] == ['read_i2c', 'report']


def test_ai_reads_are_refused_where_unsafe():
    bus = FakeBus({0x27: {0x00: b'\xff'}})
    llm = ScriptedLLM(
        ('', {'name': 'read_i2c', 'arguments': {'address': 0x27, 'register': 0, 'length': 1}}),
        ('', {'name': 'read_i2c', 'arguments': {'address': 0x50, 'register': 0, 'length': 1}}),
        ('', {'name': 'read_i2c', 'arguments': {'address': 0x40, 'register': 0x1FF, 'length': 2}}),
        ('', {'name': 'read_i2c', 'arguments': {'address': 0x40, 'register': 0, 'length': 99}}),
        ('', {'name': 'report', 'arguments': {'device': 'PCF8574', 'block': 'xpi_actuators/lcd1602',
                                               'confidence': 0.6, 'reasoning': 'address'}}))
    found = i2c.Found(1, 0x27, [])
    out = cli.ai_for_address(llm, found, bus, [0x27, 0x40])
    assert bus.writes == []
    assert all('refused' in r for r in out['reads'])
    assert out['start'] == 'ros2 launch xpi_actuators lcd1602.launch.py'
    assert llm.tools[-1] == ['report']                      # no reads left


def test_ai_block_must_be_from_the_repository():
    llm = ScriptedLLM(('', {'name': 'report', 'arguments': {
        'device': 'XYZ', 'block': 'xpi_sensors/xyz', 'confidence': 7, 'reasoning': 'r'}}))
    out = ai.Identifier(llm).identify({'bus': 'uart'})
    assert out['block'] is None and 'not a block' in out['note'] and out['confidence'] == 1.0
    assert llm.tools[0] == ['report']                       # no reader: no read tool


def test_ai_answers_in_text_and_errors():
    llm = ScriptedLLM(('Here: {"device": "AHT20", "block": "xpi_sensors/aht20", "confidence": 0.5, '
                       '"reasoning": "0x38"}', {}))
    out = ai.Identifier(llm).identify({})
    assert out['device'] == 'AHT20' and out['start'] == 'ros2 launch xpi_sensors aht20.launch.py'
    assert ai.Identifier(ScriptedLLM(('Error: timed out', {}))).identify({})['error'] == 'Error: timed out'
    free = ai.Identifier(ScriptedLLM(('probably a GPS', {}))).identify({})
    assert free['device'] is None and free['reasoning'] == 'probably a GPS'


def test_ai_catalogue_and_prompt():
    cat = ai.block_catalogue()
    assert 'BME280' in cat['xpi_sensors/bme280'] and 'xpi_realtime/ld19' in cat
    llm = ScriptedLLM(('', {'name': 'report', 'arguments': {'device': 'x', 'confidence': 0, 'reasoning': ''}}))
    ai.Identifier(llm).identify({'address': '0x76'})
    assert '- xpi_sensors/bme280: BME280' in llm.prompts[0] and '"address": "0x76"' in llm.prompts[0]


# ---------- CLI ----------

def run_cli(capsys, *argv):
    code = cli.main(list(argv))
    return code, capsys.readouterr().out


def test_identify_from_given_registers(capsys):
    code, out = run_cli(capsys, 'identify', '--address', '0x40', '--read', '0xFE=54:49', '--read', '0xFF=10:50')
    assert code == 0 and '0x40  HDC1080' in out and 'xpi_sensors hdc1080_node' in out


def test_identify_from_bytes_json(capsys, tmp_path):
    f = tmp_path / 'dump.bin'
    f.write_bytes(b''.join(tf_frame(d) for d in range(10)))
    code, out = run_cli(capsys, '--json', 'identify', '--bytes', f'@{f}', '--port', '/dev/ttyUSB1')
    data = json.loads(out)
    m = data['identify']['serial']['matches'][0]
    assert m['protocol'] == 'Benewake TF' and m['start'].endswith('port:=/dev/ttyUSB1')


def test_identify_with_ai(capsys, monkeypatch):
    llm = ScriptedLLM(('', {'name': 'report', 'arguments': {
        'device': 'Unknown 0x5A-framed sensor', 'block': '', 'confidence': 0.3,
        'reasoning': 'period 6', 'next_step': 'check the datasheet'}}))
    monkeypatch.setattr(cli, 'make_client', lambda args: llm if args.ai else None)
    code, out = run_cli(capsys, 'identify', '--bytes', 'a5 5a 01 02 03 04 a5 5a 01 02 03 04 a5 5a 01 02 03 04',
                        '--note', 'black box', '--ai', 'ollama')
    assert 'AI: Unknown 0x5A-framed sensor (confidence 0.3)' in out
    assert '"user_note": "black box"' in llm.prompts[0]


def test_scan_with_fake_hardware(capsys, monkeypatch):
    bus = FakeBus({0x76: {0xD0: b'\x60'}, 0x40: {}})
    bus.close = lambda: None
    monkeypatch.setattr(cli, 'open_bus', lambda n: bus)
    monkeypatch.setattr(checks, 'one_wire', lambda root='': [])
    llm = ScriptedLLM(('', {'name': 'report', 'arguments': {'device': 'PCA9685', 'block': 'xpi_actuators/pca9685',
                                                            'confidence': 0.4, 'reasoning': 'guess'}}))
    monkeypatch.setattr(cli, 'make_client', lambda args: llm)
    code, out = run_cli(capsys, 'scan', '--bus', '1', '--no-serial', '--ai', 'ollama')
    assert 'I2C bus 1: 0x40, 0x76' in out and '0x76  BME280' in out
    assert 'AI: PCA9685' in out and len(llm.prompts) == 1     # only the undecided address


def test_check_returns_1_on_failures(capsys, monkeypatch):
    monkeypatch.setattr(checks, 'run_all', lambda: [checks.Check('I2C', 'fail', 'none', 'enable it')])
    code, out = run_cli(capsys, 'check')
    assert code == 1 and 'FAIL I2C: none' in out and '-> enable it' in out
    code, out = run_cli(capsys, '--json', 'check')
    assert json.loads(out)['checks'][0]['status'] == 'fail'


def test_no_command_runs_checks_and_scan(capsys, monkeypatch):
    calls = []
    monkeypatch.setattr(cli, 'cmd_check', lambda a, o: calls.append('check') or False)
    monkeypatch.setattr(cli, 'cmd_scan', lambda a, o, c=None: calls.append(('scan', a.json)))
    cli.main(['--json'])
    assert calls == ['check', ('scan', True)]
