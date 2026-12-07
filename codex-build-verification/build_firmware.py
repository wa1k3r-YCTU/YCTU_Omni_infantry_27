"""Version-independent Keil build/verification. Never opens SWD or runs motors."""
from pathlib import Path
import argparse
import datetime
import hashlib
import json
import os
import re
import shutil
import subprocess

ROOT = Path(__file__).resolve().parent.parent
OUTPUT = ROOT / 'build'
CURRENT = OUTPUT / 'current.json'
KEIL = Path('D:/MDK5.36/UV4/UV4.exe')
ROLES = ('gimbal', 'chassis')
EXCLUDED_DIRS = {'.git', '.idea', '.vscode', '__pycache__', 'Objects', 'Listings',
                 'Steer-Omni_infantry_gimballll'}
EXCLUDED_SUFFIXES = {'.o', '.obj', '.d', '.dep', '.lst', '.axf', '.hex', '.bin',
                     '.map', '.crf', '.lnp', '.bak', '.zip', '.rar'}


def project(role):
    name = '2026_Steer-Omni_infantry_' + role
    return ROOT / name / name


def inputs(role):
    """Include sources, libraries and configs; reject added/deleted inputs too."""
    root = project(role)
    found = {}
    for folder, dirs, files in os.walk(str(root)):
        dirs[:] = [d for d in dirs if d not in EXCLUDED_DIRS and
                   not (Path(folder).name == 'MDK-ARM' and d == 'Omnidirectional_Infantry')]
        for name in files:
            p = Path(folder) / name
            if (p.suffix.lower() in EXCLUDED_SUFFIXES or
                    p.suffix.lower() == '.uvoptx' or '.uvguix.' in name or '.uvgui.' in name):
                continue
            found[p.relative_to(root).as_posix()] = hashlib.sha256(p.read_bytes()).hexdigest()
    if not found:
        raise RuntimeError('Missing project: ' + str(root))
    return found


def build():
    if not KEIL.is_file():
        raise RuntimeError('Keil UV4 not found: ' + str(KEIL))
    # A failed/new build invalidates the previous flash selection until success.
    OUTPUT.mkdir(exist_ok=True)
    CURRENT.write_text(json.dumps({'status': 'building'}, indent=2), encoding='utf-8')
    run = OUTPUT / ('run-' + datetime.datetime.now().strftime('%Y%m%d-%H%M%S-%f'))
    run.mkdir()
    firmware = run / 'firmware'
    firmware.mkdir()
    record = {'status': 'success', 'schema': 1, 'root': str(ROOT),
              'run': str(run.relative_to(ROOT)), 'boards': {}}
    for role in ROLES:
        before = inputs(role)
        dest = run / role
        dest.mkdir()
        for relative in before:
            out = dest / relative
            out.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(str(project(role) / relative), str(out))
        copied = {p: hashlib.sha256((dest / p).read_bytes()).hexdigest() for p in before}
        if copied != before:
            raise RuntimeError('Source changed while copying ' + role + '; rebuild.')
        log = run / (role + '-build.log')
        subprocess.run([str(KEIL), '-b', str(dest / 'MDK-ARM/Omnidirectional_Infantry.uvprojx'),
                        '-j0', '-o', str(log)], creationflags=0x08000000)
        text = log.read_text(errors='replace')
        lines = [line for line in text.splitlines() if 'Error(s)' in line or 'error:' in line.lower()]
        print(role + ': ' + '\n'.join(lines), flush=True)
        if '0 Error(s)' not in text:
            raise RuntimeError('Build failed: ' + str(log))
        products = dest / 'MDK-ARM/Omnidirectional_Infantry'
        hashes = {}
        for ext in ('hex', 'axf', 'map'):
            out = firmware / (role + '.' + ext)
            shutil.copy2(str(products / ('Omnidirectional_Infantry.' + ext)), str(out))
            hashes[ext] = hashlib.sha256(out.read_bytes()).hexdigest()
        if role == 'gimbal':
            m = (firmware / 'gimbal.map').read_text(errors='replace')
            if not re.search(r'ER_IROM1 .*Max: 0x000a0000', m, re.I):
                raise RuntimeError('Gimbal flash must reserve calibration/mode memory.')
        if inputs(role) != before:
            raise RuntimeError('Source changed during ' + role + ' build; rebuild.')
        record['boards'][role] = {'inputs': before, 'sha256': hashes,
                                 'hex': (firmware / (role + '.hex')).relative_to(ROOT).as_posix()}
    # Catch edits to the first board while the second board was compiling.
    for role in ROLES:
        if inputs(role) != record['boards'][role]['inputs']:
            raise RuntimeError('Source changed during paired build; rebuild.')
    (run / 'manifest.json').write_text(json.dumps(record, indent=2), encoding='utf-8')
    pending = OUTPUT / 'current.pending.json'
    pending.write_text(json.dumps(record, indent=2), encoding='utf-8')
    os.replace(str(pending), str(CURRENT))
    print('Build successful: build/current.json. No SWD or hardware actions.', flush=True)


def check(role):
    if not CURRENT.is_file():
        raise RuntimeError('Run firmware.ps1 -Action Build first.')
    record = json.loads(CURRENT.read_text(encoding='utf-8'))
    if record.get('status') != 'success' or Path(record.get('root', '')).resolve() != ROOT:
        raise RuntimeError('No successful build for this checkout. Build again.')
    board = record['boards'][role]
    if inputs(role) != board['inputs']:
        raise RuntimeError('Source/config/library changed for ' + role + '. Build again.')
    path = (ROOT / board['hex']).resolve()
    if OUTPUT.resolve() not in path.parents or path.suffix.lower() != '.hex':
        raise RuntimeError('Invalid firmware path.')
    if hashlib.sha256(path.read_bytes()).hexdigest() != board['sha256']['hex']:
        raise RuntimeError('Firmware SHA256 mismatch. Build again.')
    print('Verified ' + role + ': source/config/libraries and HEX SHA256 match.', flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--check', choices=ROLES)
    args = parser.parse_args()
    try:
        if args.check:
            check(args.check)
        else:
            build()
    except Exception as error:
        print('ERROR: ' + str(error), flush=True)
        raise SystemExit(1)
