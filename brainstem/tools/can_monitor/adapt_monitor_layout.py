"""Render the shared front-leg CAN6 topology into a *new* read-only monitor backend.

For the previous RK3588 voltage-only release, copy its server.py to a staging
directory and run: python adapt_monitor_layout.py INPUT.py OUTPUT.py
The prepared output preserves the release's original register reads.
"""
import argparse
import hashlib
import re
import textwrap
from pathlib import Path

LEGACY_SHA = 'bf17e164af2afc9e5be5278d84829ba26d76e58680f96368bab55ec00905cbbf'
OLD_PORTS = '''PORTS = (("spi1.0", "CAN 1"), ("spi4.0", "CAN 2"),
         ("spi4.1", "CAN 3"), ("spi1.1", "CAN 6"))
IDS = (1, 2, 3)'''
NEW_PORTS = '''# Each leg gets its own dashboard card. Both front legs share physical CAN6.
PORTS = (("FL", "spi1.1", "CAN 6", (4, 5, 6)),
         ("FR", "spi1.1", "CAN 6", (1, 2, 3)),
         ("RR", "spi4.0", "CAN 2", (1, 2, 3)),
         ("RL", "spi4.1", "CAN 3", (1, 2, 3)))
BUS_IDS = {bus: tuple(sorted({mid for _, spi, _, ids in PORTS if spi == bus for mid in ids}))
           for bus in dict.fromkeys(spi for _, spi, _, _ in PORTS if spi)}
IDS = frozenset(mid for ids in BUS_IDS.values() for mid in ids)'''

LINK_READER = '''def read_active_links(spi_root=Path("/sys/bus/spi/devices")):
    """Look up only the configured SPI devices. CAN1 must not be inspected."""
    links = {}
    for spi in BUS_IDS:
        try:
            names = [entry.name for entry in (spi_root / spi / "net").iterdir()
                     if entry.name.startswith("can") and entry.name[3:].isdigit()]
        except FileNotFoundError:
            continue
        except OSError:
            links[spi] = None
            continue
        if not names:
            continue
        links[spi] = None  # Identified in sysfs, but status unavailable.
        if len(names) != 1:
            continue
        name = names[0]
        try:
            rows = json.loads(subprocess.check_output(
                ["ip", "-j", "-d", "link", "show", "dev", name], timeout=.5))
            if (isinstance(rows, list) and len(rows) == 1 and isinstance(rows[0], dict)
                    and rows[0].get("ifname") == name and rows[0].get("parentdev") == spi):
                links[spi] = rows[0]
        except (OSError, ValueError, subprocess.SubprocessError):
            pass
    return links


'''


def restrict_link_queries(source):
    """Apply the same device allowlist to the pose tree and the voltage-only release."""
    old = '''try:
    rows = json.loads(subprocess.check_output(
        ["ip", "-j", "-details", "link", "show", "type", "can"], timeout=1.5))
    links = {r.get("parentdev"): r for r in rows}
except (OSError, ValueError, subprocess.SubprocessError):
    links = None'''
    match = re.search(r'^([ ]+)try:\n +rows = json\.loads\(subprocess\.check_output\(', source, re.M)
    if match is None:
        raise ValueError("Cannot locate old CAN enumeration")
    indent = match.group(1)
    previous = textwrap.indent(old, indent)
    replacements = (
        (previous, indent + 'links = read_active_links()'),
        ('def link_state(row):', LINK_READER + 'def link_state(row):'),
        ('row = (links or {}).get(spi, {})', 'row = (links or {}).get(spi) or {}'),
        ('"MISSING" if links is not None else "LINK-ERROR"',
         '"LINK-ERROR" if links is None or spi in links else "MISSING"'),
    )
    for old, new in replacements:
        if source.count(old) != 1:
            raise ValueError('Unexpected link query implementation near ' + old[:70])
        source = source.replace(old, new)
    return source


def render(source):
    def replace(old, new):
        nonlocal source
        if source.count(old) != 1:
            raise ValueError('Unexpected monitor implementation near ' + old[:70])
        source = source.replace(old, new)
    replace(OLD_PORTS, NEW_PORTS)
    pose = 'def sample(iface, keys):' in source
    replace('def sample(iface, keys):' if pose else 'def sample(iface):',
            'def sample(iface, ids, keys):' if pose else 'def sample(iface, ids):')
    start, end = source.index('def sample('), source.index('def link_state(')
    source = source[:start] + source[start:end].replace('in IDS', 'in ids').replace('len(IDS)', 'len(ids)') + source[end:]
    replace('for spi, label in PORTS:', 'for leg, spi, label, ids in PORTS:')
    replace('                motors = []\n                for mid in IDS:',
            '                motors = []\n                for mid in ids:')
    replace('dict(spi=spi, port=label,', 'dict(leg=leg, spi=spi, port=label,')
    replace('                for spi, _ in PORTS:', '                for spi, ids in BUS_IDS.items():')
    replace('pool.submit(sample, iface, keys)' if pose else 'pool.submit(sample, iface)',
            'pool.submit(sample, iface, ids, keys)' if pose else 'pool.submit(sample, iface, ids)')
    # CAN_ERR_FLAG in a Linux SocketCAN receive mask selects error frames.
    source = re.sub(r'(response_id\(mid\), )0xffffffff', r'\g<1>0xdfffffff', source, flags=re.I)
    source = restrict_link_queries(source)
    # This endpoint reads the shared IMU cache without waking the motor sampler.
    anchor = '            data, mime = PAGE.read_bytes(), "text/html; charset=utf-8"'
    replace(anchor, anchor + '''
        elif path == "/api/imu":
            data = json.dumps(self.server.monitor.imu.snapshot(), allow_nan=False).encode()
            mime = "application/json"
        elif path == "/api/calibration":
            data = json.dumps(self.server.calibration.snapshot(), allow_nan=False).encode()
            mime = "application/json"''')
    replace('from imu import Imu', 'from imu import Imu\nfrom calibration import Calibration')
    replace('from calibration import Calibration', 'from calibration import Calibration\nfrom model_static import serve_model')
    replace('        path = self.path.split("?")[0]', '''        path = self.path.split("?")[0]
        if serve_model(self, path):
            return''')
    replace('    server.monitor = Monitor()', '''    server.monitor = Monitor()
    server.calibration = Calibration(PORTS)
    threading.Thread(target=server.calibration.run, daemon=True).start()''')
    compile(source, 'server.py', 'exec')
    return source


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('input', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    original = args.input.read_bytes()
    if hashlib.sha256(original).hexdigest() != LEGACY_SHA:
        parser.error('Source differs from the verified voltage-only board release')
    result = render(original.decode('utf-8').replace('\r\n', '\n'))
    with args.output.open('x', encoding='utf-8', newline='\n') as f:
        f.write(result)
