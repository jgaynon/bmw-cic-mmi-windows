#!/usr/bin/env python3
"""Build the install menu's program, instmenu, with the QNX SH4 toolchain, for a CarPlay-only menu stick.

cpl/tools/build.py builds the CarPlay payload but not the menu; com/instmenu/tools/stage_menu_stick.py puts the two
together. instmenu is linked against link-only stubs of the CIC's libgf.so.1 and layermanager client library (the real
ones are on the car).

Result: <out>/instmenu and <out>/instmenu.version (the CPL_VERSION it was built with, which stage_menu_stick.py checks).
"""
import argparse
import hashlib
import os
import pathlib
import re
import subprocess
import time

REPO = pathlib.Path(__file__).resolve().parents[3]

GF_SYMBOLS = [
    'gf_dev_attach', 'gf_display_attach', 'gf_surface_attach_by_sid', 'gf_surface_get_info',
    'gf_surface_free', 'gf_context_create', 'gf_context_set_surface', 'gf_context_set_fgcolor',
    'gf_draw_begin', 'gf_draw_end', 'gf_draw_rect', 'gf_draw_flush',
]
LAYERMANAGER_LIB = 'libproject_qnxapp_collect_srvlayermanager_client.so'
LAYERMANAGER_SYMBOLS = [
    'lmgrComponentConnect', 'lmgrComponentDisconnect', 'lmgrRegisterDisplayable',
    'lmgrUnregisterDisplayable', 'lmgrGetVfb', 'lmgrUpdateVfb', 'lmgrShowDisplayables',
]


def exe(name):
    return name + '.exe' if os.name == 'nt' else name


def rel(p):
    """A path as the tools are given it: relative to REPO, where they run, so that no directory of the build machine
    can get into the binary."""
    try:
        return os.path.relpath(p, REPO)
    except ValueError:   # Windows: no relative path between two drives
        raise SystemExit(f'{p} is not on the drive of the repository ({REPO}): choose an --out on that drive') from None


def version_of():
    text = (REPO / 'cpl/src/cic/cpl_paths.h').read_text(encoding='utf-8')
    m = re.search(r'^#define CPL_VERSION "([^"]+)"', text, re.M)
    if not m:
        raise SystemExit('CPL_VERSION not found in cpl/src/cic/cpl_paths.h')
    if not re.fullmatch(r'\d{4}\.\d{1,2}\.\d{1,2}', m[1]):
        raise SystemExit(f'CPL_VERSION {m[1]!r} is not a date YYYY.M.D')
    return m[1]


def make_stub(tool, out, soname, symbols):
    asm = out / (soname + '.s')
    asm.write_bytes(('.text\n.align 2\n' + ''.join(
        f'.global {s}\n.type {s},@function\n{s}:\n .long 0\n' for s in sorted(symbols))).encode())
    tool('ntosh-as', ['-little', '-o', rel(out / (soname + '.o')), rel(asm)])
    tool('ntosh-ld', ['-EL', '-shared', '-soname', soname, '-o', rel(out / soname), rel(out / (soname + '.o'))])
    return out / soname


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--out', type=pathlib.Path, default=REPO / 'out/instmenu',
                    help='build directory (default: out/instmenu of this repository; on Windows it must be on the '
                         "repository's drive)")
    ap.add_argument('--qnx-host', default=os.environ.get('QNX_HOST'),
                    help='QNX host toolchain root (default: $QNX_HOST)')
    ap.add_argument('--qnx-target', default=os.environ.get('QNX_TARGET'),
                    help='QNX target tree (default: $QNX_TARGET)')
    args = ap.parse_args()

    if not args.qnx_host or not args.qnx_target:
        raise SystemExit('set QNX_HOST and QNX_TARGET (or pass --qnx-host / --qnx-target) to the QNX 6.3.0 SP3 toolchain')
    ver = version_of()
    out = args.out.resolve()
    rel(out)   # stops here if it is on another drive
    host = pathlib.Path(args.qnx_host).resolve()
    target = pathlib.Path(args.qnx_target).resolve()
    bin_dir = host / 'usr/bin'
    if not (bin_dir / exe('ntosh-gcc-3.3.5')).exists():
        raise SystemExit(f'QNX SH4 toolchain not found in {bin_dir}')
    env = os.environ.copy()
    env['QNX_HOST'] = str(host)
    env['QNX_TARGET'] = str(target)
    env['PATH'] = str(bin_dir) + os.pathsep + env.get('PATH', '')

    def tool(name, argv):
        cmd = [str(bin_dir / exe(name))] + [str(a) for a in argv]
        for _ in range(10):  # the old cygwin toolchain fails transiently on fork
            r = subprocess.run(cmd, env=env, cwd=REPO, capture_output=True, text=True)
            if r.returncode == 0:
                break
            if not any(k in r.stderr for k in ('fork', 'heap allocated', 'died')):
                break
            time.sleep(0.3)
        if r.returncode:
            raise SystemExit(f'FAILED: {" ".join(cmd)}\n{r.stdout}{r.stderr}')
        return r

    out.mkdir(parents=True, exist_ok=True)
    binary, sidecar = out / 'instmenu', out / 'instmenu.version'
    sidecar.unlink(missing_ok=True)   # written again once the binary is there
    stubs = out / 'stubs'
    stubs.mkdir(exist_ok=True)
    gf = make_stub(tool, stubs, 'libgf.so.1', GF_SYMBOLS)
    lmgr = make_stub(tool, stubs, LAYERMANAGER_LIB, LAYERMANAGER_SYMBOLS)

    ver_header = out / 'im_version.h'
    ver_header.write_bytes(f'#define IM_VERSION "{ver}"\n'.encode())

    obj = out / 'instmenu.o'
    tool('ntosh-gcc-3.3.5', [
        '-m4', '-ml', '-std=gnu99', '-D_QNX_SOURCE', '-Os', '-Wall',
        '-include', rel(ver_header),
        '-I', rel(REPO / 'com/instmenu/src'),
        '-I', rel(REPO / 'cpl/src/plugin'),
        '-c', rel(REPO / 'com/instmenu/src/instmenu.c'),
        '-o', rel(obj),
    ])
    tool('ntosh-gcc-3.3.5', ['-m4', '-ml', rel(obj), rel(lmgr), rel(gf), '-o', rel(binary)])
    tool('ntosh-strip', [rel(binary)])
    sidecar.write_bytes(ver.encode() + b'\n')
    digest = hashlib.sha256(binary.read_bytes()).hexdigest()
    print(f'built {binary} ({binary.stat().st_size} bytes, version {ver})')
    print(f'sha256 {digest}')


if __name__ == '__main__':
    main()
