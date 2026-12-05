"""xpi_doctor: checks the computer, finds the devices wired to it and names the block for each.

    xpi_doctor                    checks, then scan (I2C, serial, 1-Wire)
    xpi_doctor check              only the system checks
    xpi_doctor scan [--ai ollama] scan; the AI step looks at what the rules could not decide
    xpi_doctor identify --address 0x40 --read 0xFE=54:49 --read 0xFF=10:50
    xpi_doctor identify --bytes "59 59 2c 01 ..." --ai openrouter
                                  identify from what you know, without the hardware

Nothing here writes data to a device: see i2c.py and serial_probe.py for what reading involves.
"""
import argparse
import json
import os
import sys

from . import ai, checks, i2c, kb, protocols, serial_probe

MARK = {'ok': 'OK  ', 'warn': 'WARN', 'fail': 'FAIL', 'info': '    '}


def _int(s):
    return int(str(s), 0)


def parse_read(text):
    """'0xD0=0x60', '0x7E=54:49', '0x010F=ea cc' -> (register, bytes)."""
    reg, _, val = text.partition('=')
    if not val:
        raise argparse.ArgumentTypeError(f'{text}: use REGISTER=BYTES, e.g. 0xD0=0x60')
    reg = reg.strip().lower()
    try:
        number = -1 if reg in ('none', 'read', '-') else _int(reg)   # 'none=...': a plain read
    except ValueError:
        raise argparse.ArgumentTypeError(f'{text}: the register is not a number')
    return number, protocols.parse_bytes(val)


def load_bytes(arg):
    """--bytes: hex or quoted text, or @file (hex text or raw bytes)."""
    if not arg.startswith('@'):
        return protocols.parse_bytes(arg)
    with open(arg[1:], 'rb') as f:
        raw = f.read()
    try:
        text = raw.decode('ascii')
    except UnicodeDecodeError:
        return raw
    parsed = protocols.parse_bytes(text)
    return parsed if parsed != text.strip().encode('latin-1') else raw


class GivenReads:
    """A bus that answers with register values the user read elsewhere (i2cget, a logic analyser)."""

    def __init__(self, reads):
        self.reads = dict(reads)

    def read_reg(self, addr, reg, n, reg16=False):
        if reg not in self.reads:
            raise OSError('not given')
        data = self.reads[reg]
        if len(data) < n:
            raise OSError('fewer bytes given than the probe reads')
        return data[:n]

    def read(self, addr, n):
        if -1 not in self.reads:
            raise OSError('not given')
        return self.reads[-1][:n]

    def command(self, addr, cmd, n):
        return self.read_reg(addr, cmd, n, True)


def make_client(args):
    if not args.ai:
        return None
    from xpi_llm.llm_clients import llm_client_factory
    return llm_client_factory(args.ai, model=args.model or None, host=args.host or None,
                              think=False)


def ai_for_address(client, found, bus=None, present=(), deep=False, max_reads=4, extra=None):
    evidence = {'bus': 'i2c', 'i2c_bus': found.bus, 'address': f'0x{found.address:02X}',
                'rule_based_result': found.as_dict(), **(extra or {})}
    reader = None
    if bus is not None:
        def reader(addr, reg, n, reg16):
            return bus.read(addr, n) if reg < 0 else bus.read_reg(addr, reg, n, reg16)
    ident = ai.Identifier(client, reader, max_reads=max_reads,
                          may_read=lambda a: i2c.may_read(a, set(present), deep))
    return ident.identify(evidence)


def ai_for_port(client, rep, note=''):
    evidence = {'bus': 'uart', 'port': rep.port, 'usb': rep.usb, 'rule_based_result': rep.as_dict()}
    if note:
        evidence['user_note'] = note
    return ai.Identifier(client).identify(evidence)


# ---- printing ----

def say(*a):
    print(*a, flush=True)


def print_checks(results):
    say('System')
    for c in results:
        say(f'  {MARK[c.status]} {c.name}: {c.detail}')
        if c.hint and c.status in ('warn', 'fail'):
            say(f'         -> {c.hint}')


def print_found(f):
    head = f'  0x{f.address:02X}  '
    if not f.candidates:
        say(head + 'unknown: no device in the knowledge base uses this address')
        return
    top = f.candidates[0]
    proof = '; '.join(f'{r.probe.what} = {hex(r.value)}' for r in top.results if r.match)
    if f.verdict == 'identified':
        say(head + f'{top.device.name}  ({proof})')
    elif f.verdict == 'likely':
        say(head + f'likely {top.device.name}' + (f'  ({proof})' if proof else ''))
    else:
        names = ', '.join(c.device.name for c in f.candidates if c.score > -3)
        say(head + f'one of: {names}')
    start = kb.start_command(top.device) if f.verdict != 'possible' else None
    if start:
        say(f'        start: {start}')
    if f.verdict != 'possible' and top.device.note:
        say(f'        note: {top.device.note}')
    if f.skipped_writes:
        say('        (only plain reads here: a chip that acts on writes may sit at this address; '
            '--deep probes it fully)')


def print_port(rep):
    usb = rep.usb or {}
    what = usb.get('known_as') or usb.get('product') or ''
    say(f'  {rep.port}' + (f'  [{usb.get("id")} {what}]' if usb else ''))
    if rep.error:
        say(f'        {rep.error}')
    if rep.matches:
        m = rep.matches[0]
        say(f'        {m.device}: {m.protocol} at {rep.baud} baud, {m.frames} good frames'
            + (f' ({m.detail})' if m.detail else ''))
        if m.block:
            say(f'        start: {kb.serial_start(m.block, rep.port)}')
    elif not rep.error:
        say('        nothing recognised' + (' (it sends data: --ai can look at it)' if rep.samples
                                             else ' (silent at every baud rate tried)'))


def print_ai(result, indent='        '):
    if result.get('error'):
        say(f'{indent}AI: {result["error"]}')
        return
    conf = result.get('confidence')
    say(f'{indent}AI: {result.get("device") or "not identified"}'
        + (f' (confidence {conf})' if conf is not None else ''))
    if result.get('reasoning'):
        say(f'{indent}    {result["reasoning"]}')
    for r in result.get('reads', []):
        say(f'{indent}    {r}')
    if result.get('start'):
        say(f'{indent}    start: {result["start"]}')
    if result.get('alternatives'):
        say(f'{indent}    or: {", ".join(result["alternatives"])}')
    if result.get('next_step'):
        say(f'{indent}    next: {result["next_step"]}')
    if result.get('note'):
        say(f'{indent}    ({result["note"]})')


# ---- commands ----

def cmd_check(args, out):
    results = checks.run_all()
    out['checks'] = [c.as_dict() for c in results]
    if not args.json:
        print_checks(results)
    return any(c.status == 'fail' for c in results)


def open_bus(number):
    return i2c.SmbusBus(number)


def cmd_scan(args, out, client=None):
    buses = args.bus or sorted(int(p.rsplit('-', 1)[1]) for p in checks._glob('', '/dev/i2c-*'))
    out['i2c'] = []
    for n in buses:
        try:
            bus = open_bus(n)
        except (OSError, ImportError) as e:
            out['i2c'].append({'bus': n, 'error': str(e)})
            if not args.json:
                say(f'I2C bus {n}: cannot open ({e})')
            continue
        try:
            present = i2c.scan(bus)
            if not args.json:
                say(f'I2C bus {n}: ' + (', '.join(f'0x{a:02X}' for a in present) or 'no devices'))
            entries = []
            for addr in present:
                if args.no_probe:
                    f = i2c.Found(n, addr, [i2c.Candidate(d) for d in kb.candidates(addr)])
                else:
                    f = i2c.identify(bus, addr, deep=args.deep, bus_number=n)
                entry = f.as_dict()
                if not args.json:
                    print_found(f)
                if client and f.verdict != 'identified':
                    entry['ai'] = ai_for_address(client, f, None if args.no_probe else bus, present,
                                                 args.deep, args.ai_reads)
                    if not args.json:
                        print_ai(entry['ai'])
                entries.append(entry)
            out['i2c'].append({'bus': n, 'devices': entries})
        finally:
            bus.close()
    if not args.no_serial:
        ports = args.port or serial_probe.list_ports()
        if not args.json:
            say('Serial' + ('' if ports else ': no ports'))
        out['serial'] = []
        for p in ports:
            rep = serial_probe.probe_port(p, seconds=args.listen, force=args.force)
            entry = rep.as_dict()
            if not args.json:
                print_port(rep)
            weak = not rep.matches or rep.matches[0].confidence < 0.6
            if client and weak and (rep.samples or rep.usb):
                entry['ai'] = ai_for_port(client, rep)
                if not args.json:
                    print_ai(entry['ai'])
            out['serial'].append(entry)
    wire = checks.one_wire()
    out['one_wire'] = wire
    if wire and not args.json:
        say('1-Wire')
        for w in wire:
            say(f'  {w["id"]}  {w["device"]}' + (f'\n        start: {w["start"]}' if w['start'] else ''))
    if client is None and not args.json:
        say('\n(Add --ai ollama|llamacpp|openrouter|gemini|qwen for the AI step on what is left.)')
    return False


def cmd_identify(args, out, client=None):
    result = {}
    if args.address is not None:
        reads = dict(args.read or [])
        if args.live:
            bus = open_bus(args.bus_number)
            present = i2c.scan(bus)
        else:
            bus, present = GivenReads(reads), [args.address]
        f = i2c.identify(bus, args.address, deep=args.deep or not args.live, bus_number=args.bus_number)
        result['i2c'] = f.as_dict()
        if not args.json:
            say(f'I2C 0x{args.address:02X}' + ('' if args.live else ' (from the values given)'))
            print_found(f)
        if client:
            extra = {}
            if reads:
                extra['register_values_given'] = {('plain read' if k < 0 else hex(k)): v.hex(' ')
                                                  for k, v in reads.items()}
            if args.note:
                extra['user_note'] = args.note
            result['ai'] = ai_for_address(client, f, bus if args.live else None, present, args.deep,
                                          args.ai_reads, extra)
            if not args.json:
                print_ai(result['ai'])
    if args.bytes:
        data = load_bytes(args.bytes)
        rep = serial_probe.PortReport(args.port or '<port>', {'id': args.usb, 'known_as': kb.USB_IDS.get(args.usb)}
                                      if args.usb else None)
        rep.matches = protocols.identify(data)
        rep.baud = args.baud or (rep.matches[0].baud if rep.matches else None)
        rep.samples = {args.baud or 0: data}
        result['serial'] = rep.as_dict()
        result['serial']['samples'] = {str(args.baud or 'unknown'): protocols.describe_bytes(data)}
        if not args.json:
            say('Serial fragment')
            print_port(rep)
        weak = not rep.matches or rep.matches[0].confidence < 0.6
        if client and (weak or args.ai_always):
            result['serial_ai'] = ai_for_port(client, rep, args.note or '')
            if not args.json:
                print_ai(result['serial_ai'])
    if args.address is None and not args.bytes:
        raise SystemExit('identify needs --address (with --read or --live) and/or --bytes')
    out['identify'] = result
    return False


def build_parser():
    p = argparse.ArgumentParser(prog='xpi_doctor', description=__doc__.split('\n')[0],
                                formatter_class=argparse.RawDescriptionHelpFormatter,
                                epilog=__doc__.split('\n', 1)[1])
    p.add_argument('--json', action='store_true', help='machine-readable output')
    sub = p.add_subparsers(dest='command')

    def ai_opts(sp):
        sp.add_argument('--json', action='store_true', default=argparse.SUPPRESS,
                        help='machine-readable output')
        sp.add_argument('--ai', default=os.environ.get('XPI_DOCTOR_AI', ''),
                        help='LLM for the AI step: ollama, llamacpp, openai, openrouter, gemini, qwen '
                             '(env XPI_DOCTOR_AI; API keys from the usual environment variables)')
        sp.add_argument('--model', default='', help='model name (default: the client default)')
        sp.add_argument('--host', default='', help='server URL (ollama) or API base URL')
        sp.add_argument('--ai-reads', type=int, default=4, help='register reads the AI may ask for')

    sub.add_parser('check', help='system checks only').add_argument(
        '--json', action='store_true', default=argparse.SUPPRESS, help='machine-readable output')
    for name in ('scan', 'all'):
        sp = sub.add_parser(name, help='scan buses and ports' if name == 'scan' else 'checks and scan')
        sp.add_argument('--bus', type=int, action='append', help='I2C bus number (default: all)')
        sp.add_argument('--no-probe', action='store_true', help='only detect addresses, read nothing')
        sp.add_argument('--deep', action='store_true',
                        help='also probe addresses where a chip may act on writes (PCF8574, MCP4725, '
                             'TCA9548A, HT16K33)')
        sp.add_argument('--no-serial', action='store_true')
        sp.add_argument('--port', action='append', help='serial port (default: all)')
        sp.add_argument('--listen', type=float, default=1.5, help='seconds per baud rate')
        sp.add_argument('--force', action='store_true', help='read ports other processes have open')
        ai_opts(sp)
    sp = sub.add_parser('identify', help='identify from an address, register values or bytes')
    sp.add_argument('--address', type=_int, help='I2C address, e.g. 0x40')
    sp.add_argument('--read', type=parse_read, action='append',
                    help='a register value you read, REG=BYTES (repeatable): 0xD0=0x60, 0xFE=54:49')
    sp.add_argument('--live', action='store_true', help='probe the address on the bus now')
    sp.add_argument('--bus-number', type=int, default=1)
    sp.add_argument('--deep', action='store_true')
    sp.add_argument('--bytes', help='bytes the device sent: hex, "quoted text" or @file')
    sp.add_argument('--baud', type=int, help='baud rate the bytes were read at')
    sp.add_argument('--port', help='where the bytes came from (for the start command)')
    sp.add_argument('--usb', help='USB vid:pid of the adapter, e.g. 10c4:ea60')
    sp.add_argument('--note', help='anything else you know (wiring, markings on the chip)')
    sp.add_argument('--ai-always', action='store_true', help='ask the AI even after a rule matched')
    ai_opts(sp)
    return p


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    args = build_parser().parse_args(argv)
    if args.command is None:                     # no command: checks and scan, same options
        json_first = argv[:1] == ['--json']
        args = build_parser().parse_args(['all'] + (argv[1:] if json_first else argv))
        args.json = args.json or json_first
    cmd = args.command
    out = {}
    client = None
    try:
        client = make_client(args) if cmd != 'check' else None
    except (ValueError, ImportError) as e:
        raise SystemExit(f'xpi_doctor: AI step not available: {e}')
    failed = False
    if cmd in ('check', 'all'):
        failed = cmd_check(args, out)
        if cmd == 'all' and not args.json:
            say()
    if cmd in ('scan', 'all'):
        cmd_scan(args, out, client)
    if cmd == 'identify':
        cmd_identify(args, out, client)
    if args.json:
        print(json.dumps(out, indent=1, default=str))
    return 1 if failed else 0


if __name__ == '__main__':
    sys.exit(main())
