#!/usr/bin/env python3
"""Imports every node module of the installed workspace and reports missing Python packages.

Run inside the Docker image:  docker run --rm IMAGE python3 /xpi_ws/scripts/check_image_imports.py
Hardware libraries that only work on a Raspberry Pi may fail with errors other than
ModuleNotFoundError; those are listed separately and do not fail the check.
"""
import importlib
import re
import sys
from importlib.metadata import entry_points

missing, other = {}, {}
eps = [ep for ep in entry_points(group='console_scripts') if ep.value.startswith('xpi_')]
for ep in sorted(eps, key=lambda e: e.value):
    module = ep.value.split(':')[0]
    try:
        importlib.import_module(module)
    except ModuleNotFoundError as e:
        if not (e.name or '').startswith('xpi_'):
            missing.setdefault(e.name, []).append(module)
        else:
            other[module] = repr(e)
    except Exception as e:  # noqa: BLE001 - e.g. RuntimeError from RPi.GPIO off-target
        other[module] = f'{type(e).__name__}: {e}'

print(f'{len(eps)} node modules')
for name, mods in sorted(missing.items()):
    print(f'MISSING {name}: {", ".join(mods)}')
for mod, err in sorted(other.items()):
    print(f'other   {mod}: {re.sub(chr(10), " ", err)[:160]}')
sys.exit(1 if missing else 0)
