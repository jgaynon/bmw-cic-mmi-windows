#!/usr/bin/env python3
"""Stage a CarPlay-only install-menu USB stick from a built CarPlay payload and instmenu.

Android Auto is not put on this stick: the menu then offers CarPlay's items only. Run cpl/tools/build.py and
com/instmenu/tools/build_instmenu.py first; both must be of this source tree's CPL_VERSION.

The result, to be copied to the root of a FAT32 stick:
  copie_scr.sh (encoded menu launcher with the version filled in), INSTMENU/ (instmenu, cpl.sh, uninstall.sh),
  CPL/, CPLSET/, ICONS/, MFI/ (private, when there is one), VERSION, licences and notices.

Everything is checked before the output directory is touched, and the stick is put together beside it: the output is
replaced only once the new one is complete.
"""
import argparse
import hashlib
import os
import re
import shutil
import sys
from pathlib import Path

sys.dont_write_bytecode = True   # importing aa/'s encdec_sh leaves no __pycache__
REPO = Path(__file__).resolve().parents[3]
MFI_FILES = ('certificate.p7b', 'identity.pk8')   # the only files ever taken from an MFi directory
VERSION_RE = r'\d{4}\.\d{1,2}\.\d{1,2}'
LAUNCHER = REPO / 'com/instmenu/installer/copie_scr.plain.sh'
SCRIPTS = {
    'INSTMENU/cpl.sh': REPO / 'cpl/installer/copie_scr.plain.sh',
    'INSTMENU/uninstall.sh': REPO / 'com/instmenu/installer/uninstall.plain.sh',
}
NOTICES = {
    'INSTMENU-LICENSE.md': REPO / 'com/instmenu/LICENSE.md',
    'INSTMENU-NOTICE.md': REPO / 'com/instmenu/NOTICE.md',
    'AAPLUGIN-LICENSE.md': REPO / 'cpl/src/dsp/LICENSE.md',
    'AAPLUGIN-NOTICE.md': REPO / 'cpl/src/dsp/NOTICE.md',
    'LICENCE.rtlwifi-firmware.txt': REPO / 'com/wireless/realtek/LICENCE.rtlwifi-firmware.txt',
    'LICENSE': REPO / 'cpl/LICENSE',
    'NOTICE': REPO / 'NOTICE',
}


def version_of():
    text = (REPO / 'cpl/src/cic/cpl_paths.h').read_text(encoding='utf-8')
    m = re.search(r'^#define CPL_VERSION "([^"]+)"', text, re.M)
    if not m:
        raise SystemExit('CPL_VERSION not found in cpl/src/cic/cpl_paths.h')
    if not re.fullmatch(VERSION_RE, m[1]):
        raise SystemExit(f'CPL_VERSION {m[1]!r} is not a date YYYY.M.D')
    return m[1]


def check_version_file(f, ver, rebuild):
    if not f.is_file():
        raise SystemExit(f'{f} is missing: build it again with {rebuild}')
    got = f.read_text(encoding='utf-8', errors='replace').strip()
    if not re.fullmatch(VERSION_RE, got):
        raise SystemExit(f'{f}: {got[:40]!r} is not a version YYYY.M.D: build it again with {rebuild}')
    if got != ver:
        raise SystemExit(f'{f} is version {got}, the source tree is {ver}: build it again with {rebuild}')


def same(a, b):
    try:
        return a == b or os.path.samefile(a, b)
    except OSError:   # one of them does not exist
        return False


def within(p, d):
    """p is d or lies in it."""
    return any(same(q, d) for q in (p, *p.parents))


def check_out(out, inputs, force):
    """Stop unless `out` (resolved) may be created or replaced."""
    if out == out.parent or os.path.ismount(out):
        raise SystemExit(f'--out {out} is the root of a file system: stage into a directory, then copy its contents '
                         'to the stick')
    if within(Path.home().resolve(), out):
        raise SystemExit(f'--out {out} is or contains the home directory')
    for what, d in inputs:
        if within(out, d) or within(d, out):
            raise SystemExit(f'--out {out} overlaps {what} {d}: choose a directory apart from the inputs')
    if within(REPO, out):
        raise SystemExit(f'--out {out} is or contains the source tree')
    if within(out, REPO) and not any(within(out, d) and not same(out, d) for d in (REPO / 'out', REPO / 'cpl/out')):
        raise SystemExit(f'--out {out} is in the source tree: there, only a directory below out/ or cpl/out/ will do')
    if out.exists():
        if not out.is_dir():
            raise SystemExit(f'--out {out} exists and is not a directory')
        if any(out.iterdir()) and not force:
            raise SystemExit(f'--out {out} is not empty: --force deletes everything in it and stages the stick there')


def mfi_dir(given, cpl_usb):
    """The directory to take the MFi identity from, or None."""
    d = given or cpl_usb / 'MFI'
    if given is None and not d.exists():
        return None
    missing = [n for n in MFI_FILES if not (d / n).is_file()]
    if missing:
        raise SystemExit(f'MFi directory {d} lacks {", ".join(missing)}')
    return d


def replace_dir(new, out):
    """Put the finished `new` in the place of `out`; the old `out` is deleted only once that has worked."""
    old = None
    if out.exists():
        old = out.with_name(f'{out.name}.old-{os.getpid()}')
        out.rename(old)
    try:
        new.rename(out)
    except OSError:
        if old:
            old.rename(out)
        raise
    if old:
        shutil.rmtree(old)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--cpl-usb', type=Path, default=REPO / 'cpl/out/usb',
                    help='CarPlay payload made by cpl/tools/build.py (default: cpl/out/usb of this repository)')
    ap.add_argument('--instmenu', type=Path, default=REPO / 'out/instmenu/instmenu',
                    help='instmenu binary made by build_instmenu.py (default: out/instmenu/instmenu of this repository)')
    ap.add_argument('--out', type=Path, default=REPO / 'out/menu-usb',
                    help='staging directory, not the stick itself; its whole contents are replaced (with --force, '
                         'if it is not empty). Default: out/menu-usb of this repository')
    ap.add_argument('--force', action='store_true',
                    help='replace a staging directory that is not empty: everything in it is deleted')
    ap.add_argument('--mfi', type=Path, default=None,
                    help='directory with certificate.p7b and identity.pk8 (default: MFI/ of the payload, if there)')
    ap.add_argument('--drive', choices=('0', '1'), default=None,
                    help='CPLSET/drive.txt: 0 = LHD, 1 = RHD (default: as in the payload)')
    ap.add_argument('--autostart', choices=('on', 'off'), default=None,
                    help='CarPlay\'s Auto-open: on removes CPLSET/autostart.off, off writes it (default: as in the payload)')
    args = ap.parse_args()

    # Checks and inputs first: nothing is written before all of them are good.
    ver = version_of()
    cpl_usb, binary, out = args.cpl_usb.resolve(), args.instmenu.resolve(), args.out.resolve()
    if not (cpl_usb / 'CPL/CPPlugin.so').is_file():
        raise SystemExit(f'not a CarPlay USB payload: {cpl_usb} (cpl/tools/build.py makes it)')
    for d in ('CPLSET', 'ICONS'):
        if not (cpl_usb / d).is_dir():
            raise SystemExit(f'CarPlay USB payload {cpl_usb} lacks {d}/')
    check_version_file(cpl_usb / 'VERSION', ver, 'cpl/tools/build.py')
    if not binary.is_file():
        raise SystemExit(f'instmenu binary not found: {binary} (com/instmenu/tools/build_instmenu.py makes it)')
    sidecar = binary.with_name(binary.name + '.version')
    if sidecar.exists():
        check_version_file(sidecar, ver, 'com/instmenu/tools/build_instmenu.py')
    else:
        print(f'note: no {sidecar.name} beside {binary}: its version is not checked')
    mfi = mfi_dir(args.mfi.resolve() if args.mfi else None, cpl_usb)
    for f in (LAUNCHER, *SCRIPTS.values(), *NOTICES.values()):
        if not f.is_file():
            raise SystemExit(f'missing in the source tree: {f}')
    launcher = LAUNCHER.read_bytes().replace(b'\r\n', b'\n')
    if launcher.count(b'@VERSION@') != 1:
        raise SystemExit('menu launcher does not contain exactly one @VERSION@ placeholder')
    sys.path.insert(0, str(REPO / 'aa/tools'))
    from encdec_sh import transform  # noqa: E402

    inputs = [('--cpl-usb', cpl_usb), ('the directory of --instmenu', binary.parent)]
    if mfi:
        inputs.append(('the MFi directory', mfi))
    check_out(out, inputs, args.force)

    out.parent.mkdir(parents=True, exist_ok=True)
    new = out.with_name(f'{out.name}.new-{os.getpid()}')
    new.mkdir()
    try:
        for d in ('CPL', 'CPLSET', 'ICONS'):
            shutil.copytree(cpl_usb / d, new / d)
        if mfi:
            (new / 'MFI').mkdir()
            for name in MFI_FILES:
                shutil.copyfile(mfi / name, new / 'MFI' / name)
        if args.drive is not None:
            (new / 'CPLSET/drive.txt').write_bytes(args.drive.encode() + b'\n')
        if args.autostart == 'off':
            (new / 'CPLSET/autostart.off').write_bytes(b'1\n')
        elif args.autostart == 'on':
            (new / 'CPLSET/autostart.off').unlink(missing_ok=True)
        (new / 'VERSION').write_bytes(ver.encode() + b'\n')
        (new / 'copie_scr.sh').write_bytes(transform(launcher.replace(b'@VERSION@', ver.encode())))
        (new / 'INSTMENU').mkdir()
        shutil.copyfile(binary, new / 'INSTMENU/instmenu')
        for dst, src in SCRIPTS.items():
            (new / dst).write_bytes(src.read_bytes().replace(b'\r\n', b'\n'))
        for dst, src in NOTICES.items():
            shutil.copyfile(src, new / dst)
        replace_dir(new, out)
    finally:
        shutil.rmtree(new, ignore_errors=True)   # gone already when all went well

    for p in sorted(out.rglob('*')):
        if p.is_file():
            print(f'{p.stat().st_size:9d} {hashlib.sha256(p.read_bytes()).hexdigest()[:16]} {p.relative_to(out).as_posix()}')
    if mfi:
        print('MFI/: certificate.p7b + identity.pk8 (private: do not publish)')
    else:
        print('MFI/: MISSING, no certificate.p7b + identity.pk8 on this stick (see --mfi)')
    print(f'== CarPlay-only menu stick {ver}: {out}')


if __name__ == '__main__':
    main()
