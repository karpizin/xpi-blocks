#!/usr/bin/env python3
"""Fail if a package in requirements-{amd64,arm64}.lock has a known vulnerability.

Runs pip-audit (pip install pip-audit) on both locks. Exact versions listed in
requirements-audit-exceptions.txt are accepted, with the reason written there; anything
else fails. An exception whose version is no longer in a lock is reported as stale.
"""
import json
import pathlib
import subprocess
import sys
import tempfile

ROOT = pathlib.Path(__file__).resolve().parent.parent
LOCKS = ['requirements-amd64.lock', 'requirements-arm64.lock']
EXCEPTIONS = ROOT / 'requirements-audit-exceptions.txt'


def norm(name):
    return name.lower().replace('_', '-').replace('.', '-')


def exceptions():
    accepted = set()
    for line in EXCEPTIONS.read_text().splitlines():
        line = line.split('#', 1)[0].strip()
        if line:
            name, _, version = line.partition('==')
            if not version:
                sys.exit(f'{EXCEPTIONS.name}: expected NAME==VERSION, got {line!r}')
            accepted.add((norm(name), version.strip()))
    return accepted


def audit(lock):
    with tempfile.NamedTemporaryFile(suffix='.json') as out:
        cmd = [sys.executable, '-m', 'pip_audit', '-r', str(ROOT / lock), '--no-deps',
               '--disable-pip', '--progress-spinner', 'off', '-f', 'json', '-o', out.name]
        r = subprocess.run(cmd, capture_output=True, text=True)
        if r.returncode not in (0, 1):            # 1: vulnerabilities found
            sys.exit(f'pip-audit failed on {lock}:\n{r.stderr}')
        return json.load(open(out.name))['dependencies']


def main():
    accepted = exceptions()
    used, failed = set(), False
    for lock in LOCKS:
        for dep in audit(lock):
            key = (norm(dep['name']), dep.get('version', ''))
            vulns = dep.get('vulns') or []
            if not vulns:
                continue
            ids = ', '.join(sorted({v['id'] for v in vulns}))
            if key in accepted:
                used.add(key)
                print(f'{lock}: accepted {dep["name"]}=={key[1]} ({len(ids.split(", "))} known, '
                      f'see {EXCEPTIONS.name})')
            else:
                failed = True
                fixes = sorted({f for v in vulns for f in v.get('fix_versions', [])})
                print(f'::error::{lock}: {dep["name"]}=={key[1]} has known vulnerabilities: {ids}; '
                      f'fixed in {", ".join(fixes) or "no release yet"}')
    for name, version in sorted(accepted - used):
        print(f'::warning::{EXCEPTIONS.name}: {name}=={version} is no longer vulnerable or not in '
              f'the locks: remove the line')
    if failed:
        print(f'Upgrade the package (scripts/update-requirements-lock.sh --upgrade-package NAME) or, '
              f'if it cannot be upgraded, add NAME==VERSION with the reason to {EXCEPTIONS.name}.')
    return 1 if failed else 0


if __name__ == '__main__':
    sys.exit(main())
