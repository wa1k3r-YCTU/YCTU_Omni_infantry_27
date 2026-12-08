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
import time

ROOT = Path(__file__).resolve().parent.parent
OUTPUT = ROOT / 'build'
CURRENT = OUTPUT / 'current.json'
KEIL = Path('D:/MDK5.36/UV4/UV4.exe')
ROLES = ('gimbal', 'chassis')
CACHE = OUTPUT / 'keil-cache'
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
    found['@shared/control_config.h'] = hashlib.sha256((ROOT/'control_config.h').read_bytes()).hexdigest()
    return found


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def reusable(role, before):
    """Locate the latest successful snapshot, even after an interrupted build.
    Reuse only exact inputs and verified products; never use partial outputs.
    """
    for file in sorted(OUTPUT.glob('run-*/manifest.json'), reverse=True):
        try:
            record = json.loads(file.read_text(encoding='utf-8'))
            board = record['boards'][role]
            if record.get('status') != 'success' or Path(record['root']).resolve() != ROOT:
                continue
            if board['inputs'] != before:
                continue
            hexfile = (ROOT / board['hex']).resolve()
            if OUTPUT.resolve() not in hexfile.parents:
                continue
            products = {ext: hexfile.with_suffix('.' + ext) for ext in ('hex', 'axf', 'map')}
            if all(p.is_file() and digest(p) == board['sha256'][ext] for ext, p in products.items()):
                return products
        except (KeyError, ValueError, OSError):
            continue
    return None


def sync_cache(role, before):
    """Preserve timestamps of unchanged files for Keil's dependency checker."""
    name = '2026_Steer-Omni_infantry_' + role
    dest = CACHE / name / name
    dest.mkdir(parents=True, exist_ok=True)
    statefile = CACHE / (role + '-inputs.json')
    old = json.loads(statefile.read_text(encoding='utf-8')) if statefile.exists() else {}
    # New/deleted files or project/linker changes can affect the source graph:
    # force Keil to rebuild in those cases instead of trusting old objects.
    structural = set(old) != set(before) or any(
        old.get(k) != value and Path(k).suffix.lower() in ('.uvprojx', '.sct', '.lib', '.a')
        for k, value in before.items())
    for relative in set(old) - set(before):
        if relative.startswith('@shared/'):
            continue
        path = (dest / relative).resolve()
        if dest.resolve() not in path.parents:
            raise RuntimeError('Invalid cache path.')
        if path.is_file():
            path.unlink()
    for relative, expected in before.items():
        shared = relative.startswith('@shared/')
        source = ROOT / 'control_config.h' if shared else project(role) / relative
        target = CACHE / 'control_config.h' if shared else dest / relative
        if not target.is_file() or digest(target) != expected:
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(str(source), str(target))
            # Restoring a file from Git can give it an old mtime. Mark actual
            # content changes now so Keil cannot retain the old compiled object.
            os.utime(str(target), None)
        if digest(target) != expected:
            raise RuntimeError('Source changed while synchronizing ' + relative)
    # Write only after compilation succeeds. Failure requires another build.
    return dest, statefile, structural


def build_unlocked():
    started = time.monotonic()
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
        log = run / (role + '-build.log')
        cached = reusable(role, before)
        if cached:
            log.write_text('0 Error(s): unchanged inputs; SHA256-verified products reused.\n', encoding='utf-8')
            print(role + ': unchanged, reuse verified firmware (Keil skipped).', flush=True)
            mode = 'unchanged'
        else:
            dest, statefile, structural = sync_cache(role, before)
            mode = 'full' if structural else 'incremental'
            print(role + ': ' + mode + ' build...', flush=True)
            # -b respects dependencies; -r rebuilds for graph/library changes.
            subprocess.run([str(KEIL), '-r' if structural else '-b',
                            str(dest / 'MDK-ARM/Omnidirectional_Infantry.uvprojx'),
                            '-j0', '-o', str(log)], creationflags=0x08000000)
            text = log.read_text(errors='replace')
            lines = [line for line in text.splitlines() if 'Error(s)' in line or 'error:' in line.lower()]
            print(role + ': ' + '\n'.join(lines), flush=True)
            if '0 Error(s)' not in text:
                raise RuntimeError('Build failed: ' + str(log))
            products = dest / 'MDK-ARM/Omnidirectional_Infantry'
            cached = {ext: products / ('Omnidirectional_Infantry.' + ext) for ext in ('hex', 'axf', 'map')}
            statefile.write_text(json.dumps(before, indent=2), encoding='utf-8')
        hashes = {}
        for ext in ('hex', 'axf', 'map'):
            out = firmware / (role + '.' + ext)
            shutil.copy2(str(cached[ext]), str(out))
            hashes[ext] = hashlib.sha256(out.read_bytes()).hexdigest()
        if role == 'gimbal':
            m = (firmware / 'gimbal.map').read_text(errors='replace')
            if not re.search(r'ER_IROM1 .*Max: 0x000a0000', m, re.I):
                raise RuntimeError('Gimbal flash must reserve calibration/mode memory.')
        if inputs(role) != before:
            raise RuntimeError('Source changed during ' + role + ' build; rebuild.')
        record['boards'][role] = {'inputs': before, 'sha256': hashes, 'build_mode': mode,
                                 'hex': (firmware / (role + '.hex')).relative_to(ROOT).as_posix()}
    # Catch edits to the first board while the second board was compiling.
    for role in ROLES:
        if inputs(role) != record['boards'][role]['inputs']:
            raise RuntimeError('Source changed during paired build; rebuild.')
    (run / 'manifest.json').write_text(json.dumps(record, indent=2), encoding='utf-8')
    pending = OUTPUT / 'current.pending.json'
    pending.write_text(json.dumps(record, indent=2), encoding='utf-8')
    os.replace(str(pending), str(CURRENT))
    print('Build successful in {:.1f}s: build/current.json. No SWD or hardware actions.'.format(time.monotonic()-started), flush=True)


def build():
    # Persistent Windows file lock is released even on process termination.
    # Concurrent CLion/terminal invocations must not overwrite the same cache.
    import msvcrt
    OUTPUT.mkdir(exist_ok=True)
    with (OUTPUT / 'keil-build.lock').open('a+b') as handle:
        handle.seek(0, 2)
        if not handle.tell():
            handle.write(b'0')
            handle.flush()
        handle.seek(0)
        try:
            msvcrt.locking(handle.fileno(), msvcrt.LK_NBLCK, 1)
        except OSError:
            raise RuntimeError('Another Build is running; wait for it to finish.')
        try:
            build_unlocked()
        finally:
            handle.seek(0)
            msvcrt.locking(handle.fileno(), msvcrt.LK_UNLCK, 1)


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
