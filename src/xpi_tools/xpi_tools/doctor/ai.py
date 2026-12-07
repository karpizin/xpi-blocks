"""AI identification: an LLM reasons over the evidence and may ask for more register reads.

The model gets the address, what the probes read, the candidates from the knowledge base, the
serial bytes and USB IDs, and the list of blocks in this repository. It can call ``read_i2c`` to
read a register that would tell the candidates apart (xpi_doctor checks the address and does the
read only where the probe rules allow it: never a write of data) and ends with ``report``. The
answer is advice: the block must be one of this repository's, the confidence is the model's own,
and the deterministic results stay next to it in the report.

Any client of xpi_llm works: a local model (Ollama, llama.cpp) keeps the data on the robot.
"""
import json
import re

from . import kb

MAX_READ = 32

TOOLS = [
    {'type': 'function', 'function': {
        'name': 'read_i2c',
        'description': 'Read bytes from an I2C device (read only). Writes the register pointer '
                       '(8 or 16 bit), then reads; register -1 reads without a pointer.',
        'parameters': {'type': 'object', 'properties': {
            'address': {'type': 'integer', 'description': '7-bit I2C address'},
            'register': {'type': 'integer', 'description': 'register, or -1 for a plain read'},
            'length': {'type': 'integer', 'description': f'bytes to read, 1..{MAX_READ}'},
            'register_16bit': {'type': 'boolean'},
            'why': {'type': 'string', 'description': 'what the value would tell apart'}},
            'required': ['address', 'register', 'length']}}},
    {'type': 'function', 'function': {
        'name': 'report',
        'description': 'The final identification.',
        'parameters': {'type': 'object', 'properties': {
            'device': {'type': 'string', 'description': 'chip or module, e.g. "BME280"'},
            'block': {'type': 'string', 'description': 'package/launch of a block from the list, or ""'},
            'confidence': {'type': 'number', 'description': '0..1'},
            'reasoning': {'type': 'string', 'description': 'the evidence that decided it, briefly'},
            'alternatives': {'type': 'array', 'items': {'type': 'string'}},
            'next_step': {'type': 'string', 'description': 'what the user should check or do next'}},
            'required': ['device', 'confidence', 'reasoning']}}},
]


def block_catalogue():
    """The blocks the model may name: 'package/launch: devices'."""
    by_block = {}
    for d in kb.I2C_DEVICES:
        key = '/'.join(d.block) if d.block and d.block[1] else None
        if key:
            by_block.setdefault(key, []).append(d.name)
    for key, (pkg, launch) in {
        'NMEA GNSS': ('xpi_sensors', 'gps'), 'u-blox RTK GNSS': ('xpi_sensors', 'gps_rtk'),
        'LD19 / LD06 LiDAR': ('xpi_realtime', 'ld19'), 'Benewake TF LiDARs': ('xpi_sensors', 'tf_lidar'),
        'Plantower PMS5003': ('xpi_sensors', 'pms5003'), 'HLK LD2450 / LD6004 radar': ('xpi_sensors', 'mmwave_radar'),
        'SBUS receiver': ('xpi_inputs', 'sbus'), 'CRSF / ELRS receiver': ('xpi_inputs', 'crsf'),
        'PPM receiver': ('xpi_inputs', 'ppm'), 'Meshtastic node': ('xpi_comms', 'meshtastic_swarm'),
        'HC-12 radio': ('xpi_comms', 'hc12'), 'LTE modem': ('xpi_comms', 'lte_modem'),
        'micro-ROS motor board (xpi_mcu)': ('xpi_projects', 'rover_mcu'),
        'DS18B20 (1-Wire)': ('xpi_sensors', 'ds18b20'), 'ReSpeaker mic array': ('xpi_sensors', 'respeaker'),
        'Modbus RTU devices': ('xpi_comms', 'modbus_rtu'), 'EPEVER solar charger': ('xpi_sensors', 'epever'),
    }.items():
        by_block.setdefault(f'{pkg}/{launch}', []).append(key)
    return by_block


PROMPT = """You are the hardware identification step of xpi_doctor (xpi-blocks: ROS 2 blocks for a \
Raspberry Pi). Identify the device behind the evidence below.

How to work:
- Use what you know from datasheets: I2C addresses, ID / WHO_AM_I registers and their values, \
power-on register defaults, frame formats, checksums and baud rates.
- Many chips share an address: decide by register values, not by the address alone. A matched \
ID register outweighs a power-on default, which a running driver may have changed.
- If a read would separate the candidates and read_i2c is offered, call it (one read per call). \
Do not invent values you could read. Reads already done are listed under "Reads so far".
- Finish with the report tool. "block" must be one key of the block list or "" when no block \
fits; then say in next_step what the user can do. Be honest about uncertainty.

Blocks in this repository (package/launch: devices):
{blocks}

Evidence:
{evidence}

Reads so far:
{history}
"""


def _extract_json(text):
    """The first JSON object in a text answer (models without tool calling)."""
    m = re.search(r'\{.*\}', text or '', re.S)
    if not m:
        return None
    try:
        value = json.loads(m.group(0))
    except ValueError:
        return None
    return value if isinstance(value, dict) else None


class Identifier:
    """reader(address, register, length, reg16) -> bytes, or None when reads are not possible."""

    def __init__(self, client, reader=None, max_reads=4, may_read=None):
        self.client = client
        self.reader = reader
        self.max_reads = max_reads
        self.may_read = may_read or (lambda addr: True)

    def identify(self, evidence):
        history = []
        blocks = block_catalogue()
        catalogue = '\n'.join(f'- {k}: {", ".join(v)}' for k, v in sorted(blocks.items()))
        for _ in range(self.max_reads + 2):
            can_read = self.reader is not None and len(history) < self.max_reads
            prompt = PROMPT.format(blocks=catalogue, evidence=json.dumps(evidence, indent=1),
                                   history='\n'.join(history) or '(none)')
            if not can_read:
                prompt += '\nNo more reads are possible: call report now.\n'
            tools = TOOLS if can_read else TOOLS[1:]
            text, call = self.client.generate(prompt, tools=tools, temperature=0.2, max_tokens=1200)
            if call.get('name') == 'read_i2c' and can_read:
                history.append(self._read(call.get('arguments') or {}))
                continue
            if call.get('name') == 'report':
                return self._finish(call.get('arguments') or {}, blocks, history)
            if text.startswith('Error:'):
                return {'error': text, 'reads': history}
            answer = _extract_json(text)
            if answer and 'device' in answer:
                return self._finish(answer, blocks, history)
            return {'device': None, 'reasoning': text.strip()[:800], 'reads': history,
                    'note': 'the model answered in free text'}
        return {'error': 'the model kept reading without a report', 'reads': history}

    def _read(self, args):
        try:
            addr = int(args.get('address'))
            reg = int(args.get('register', -1))
            n = int(args.get('length', 1))
        except (TypeError, ValueError):
            return f'read_i2c({args}): refused, address/register/length must be integers'
        reg16 = bool(args.get('register_16bit'))
        label = f'read_i2c(0x{addr:02X}, reg {"none" if reg < 0 else hex(reg)}, {n} bytes)'
        if not 1 <= n <= MAX_READ or reg > 0xFFFF or (reg > 0xFF and not reg16):
            return f'{label}: refused, length 1..{MAX_READ}, register up to 0xFF (0xFFFF with register_16bit)'
        if not self.may_read(addr):
            return f'{label}: refused, no device there or writes are not safe at this address'
        try:
            data = self.reader(addr, reg, n, reg16)
        except OSError as e:
            return f'{label}: no answer ({e.__class__.__name__})'
        return f'{label} -> {data.hex(" ")}'

    @staticmethod
    def _finish(answer, blocks, history):
        block = str(answer.get('block') or '').strip()
        out = {
            'device': str(answer.get('device') or '').strip() or None,
            'confidence': _clamp(answer.get('confidence')),
            'reasoning': str(answer.get('reasoning') or '').strip(),
            'alternatives': [str(a) for a in answer.get('alternatives') or []][:5],
            'next_step': str(answer.get('next_step') or '').strip(),
            'reads': history,
        }
        if block in blocks:
            pkg, launch = block.split('/')
            out['block'] = block
            out['start'] = f'ros2 launch {pkg} {launch}.launch.py'
        elif block:
            out['block'] = None
            out['note'] = f'the model named "{block}", which is not a block of this repository'
        return out


def _clamp(v):
    try:
        return round(min(1.0, max(0.0, float(v))), 2)
    except (TypeError, ValueError):
        return None
