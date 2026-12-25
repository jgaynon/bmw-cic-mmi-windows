#!/usr/bin/env python3
"""Build CPPlugin (wired and wireless CarPlay) for the BMW CIC HIGH (QNX 6.3.2, SH4 little-endian)
and stage the USB stick.

CarPlay only. Android Auto is a separate plugin (AAPlugin, aa/, upstream unmodified) installed by
its own stick; this stick and its installer never touch it (Plugins/AAP, /mnt/hbdebug/aap).
CarPlay's own cicaalive (the DM642 feeder) and dspload (DSP image patch, byte compares, reboot)
are AAPlugin's code with our changes, in cpl/src/dsp/, built here and installed in /mnt/hbdebug/cpl.
From aa/ only mbed TLS (default MBEDTLS_DIR) and the encoder for copie_scr.sh (aa/tools/encdec_sh.py)
are used.

Modelled on aa/tools/build.py (AAPlugin's) and uses the same toolchain: the GNU ntosh-* tools
of QNX Momentics 6.3.0 SP3 (gcc 3.3.5).

Requirements:
  * QNX_HOST / QNX_TARGET of the QNX Momentics 6.3.0 SP3 SH4 toolchain
  * TI_CGT of the TI C6000 7.4.24 compiler for the DM642 H.264 decoder blobs (com/c64avc), unless --no-blob
  * mbed TLS 3.6.x source tree. MBEDTLS_DIR defaults to ../aa/third_party/mbedtls
  * ICONS_DIR: CarPlay OEM exit icon PNGs (+ optional label.txt), made by cpl/tools/make_oem_icon.py
  * Optional: MFI_DIR (certificate.p7b, identity.pk8; private, left out of the zip),
    DSP_BUILD (default build/dsp at the repo root), STOCK_IMAGE_<image> (optional stock dvd_dm642.bin)
  * Python 3.9+
  * On Windows: Git for Windows (its bash runs the DSP build); see cpl/README.md

Usage:  python3 cpl/tools/build.py [--out DIR] [--no-blob]    (DIR defaults to cpl/out)
Result: DIR/usb/                    copy its contents to the root of a FAT32 USB stick:
          copie_scr.sh              encoded CarPlay installer (cpl/installer/copie_scr.plain.sh)
          CPL/                      CPPlugin.so, libcicplay.so, auxsrc, cicaalive, dspload,
                                    CPPlugin.xml, CPPlugin.manifest, install.sh, fw/, h264blob*.bin
          CPLSET/                   settings from cpl/stick/CPLSET/
          ICONS/                    OEM exit icons from ICONS_DIR
          MFI/                      MFi identity from MFI_DIR (when set; not in the zip)
          VERSION                   CPL_VERSION (cpl/src/cic/cpl_paths.h, YYYY.M.D)
        DIR/cic_cpl-<version>.zip   release zip (stick without MFI/)
        DIR/cic_cpl-recovery.zip    standalone CarPlay uninstall/recovery stick
"""
import argparse
import hashlib
import json
import os
import re
import shutil
import struct
import subprocess
import sys
import time
import zipfile
from pathlib import Path

sys.dont_write_bytecode = True   # importing aa/'s encdec_sh leaves no __pycache__
ROOT = Path(__file__).resolve().parents[1]
REPO = ROOT.parent
AA = REPO / 'aa'
DSP = REPO / 'com/c64avc'
SRC = ROOT / 'src'
DSP_BUILD = Path(os.environ.get('DSP_BUILD') or REPO / 'build/dsp')
# h264blob.bin = "AAPB" header (5 LE words: magic, format, load address, length,
# FNV-1a 32 of the data), then blob.bin. dspload (cpl/src/dsp/dspload) checks all of it.
BLOB_FILE_MAGIC, BLOB_FILE_FORMAT = 0x42504141, 1
BLOB_HDR_MAGIC, BLOB_HDR_VERSIONS = 0x42435641, (1, 2)   # 'AVCB'; versions dspload accepts
DSP_IMAGES = ('2356132', '2363004', '2362340', '2362232', '2026684')


def rel(p):
    """A source or -I path as the compiler is given it: relative to ROOT, where Tool.run runs it. gcc writes paths as it
    was given them into the binary: __FILE__ (lwIP's and mbed TLS's asserts, in .rodata, which no strip removes) and
    gcc 3.3's names for anonymous namespaces (_GLOBAL__N_<path>..., some in .dynsym). gcc 3.3.5 has no
    -ffile-prefix-map, so absolute paths would put the build machine's directories on the stick."""
    try:
        return os.path.relpath(p, ROOT)
    except ValueError:   # Windows: no relative path between two drives
        raise SystemExit(f'{p} is not on the drive of the repository ({REPO}): --out and MBEDTLS_DIR must be on that '
                         'drive, because the compiler is only given relative paths') from None


def package_version_flags(b, version):
    """PACKAGE_VERSION as compiler arguments. On Windows, -DPACKAGE_VERSION="x" with quotes does not survive
    the Windows->Cygwin command line; a generated header pulled in with -include does."""
    if os.name != 'nt':
        return ['-DPACKAGE_VERSION="%s"' % version]
    h = b / 'pkgver' / (version + '.h')
    h.parent.mkdir(parents=True, exist_ok=True)
    h.write_bytes(('#define PACKAGE_VERSION "%s"\n' % version).encode())
    return ['-include', rel(h)]


def third_party_sources(lib):
    """The files of third_party/<lib> the builds compile, as third_party/sources.txt lists them (faad2, lwip and
    monocypher are whole upstream trees, git submodules: only these are built)."""
    srcs = []
    for line in (ROOT / 'third_party/sources.txt').read_text().splitlines():
        f = line.split()
        if len(f) == 2 and not f[0].startswith('#') and f[0] == lib:
            srcs.append(ROOT / 'third_party' / lib / f[1])
    missing = [s for s in srcs if not s.is_file()]
    if not srcs or missing:
        raise SystemExit(f'third_party/{lib}: {"no files listed" if not srcs else f"missing {missing[0]}"} '
                         '(git submodule update --init?)')
    return srcs


def patched_tree(b, lib, *patches, src=None):
    """A copy of third_party/<lib> (or `src`, when given) under the build directory with these files of patches/
    applied, one after the other; the source tree is never modified. Every context and removed line must be where the
    patch says it is."""
    if src is None:
        src = ROOT / 'third_party' / lib
        third_party_sources(lib)   # stops here if the submodule is not checked out
    else:
        src = Path(src)
    dst = b / 'patched' / lib
    files, name, at = {}, None, 0
    for patch, line in ((p, l) for p in patches for l in (ROOT / 'patches' / p).read_text(encoding='latin-1').splitlines()):
        if line.startswith('--- '):
            old = line[4:].split('\t')[0]
        elif line.startswith('+++ '):
            name = line[4:].split('\t')[0][2:]
            f = files.get(name)
            files[name] = [f[1] + f[0][f[2]:] if f else [] if old == '/dev/null' else
                           (src / name).read_text(encoding='latin-1').splitlines(), [], 0]   # old lines, new lines, read
        elif line.startswith('@@ '):
            at = int(re.match(r'@@ -(\d+)', line)[1]) - 1
            f = files[name]
            f[1] += f[0][f[2]:max(at, 0)]
            f[2] = max(at, 0)
        elif name and line[:1] in (' ', '-', '+'):
            f = files[name]
            if line[0] != '+':
                if f[2] >= len(f[0]) or f[0][f[2]] != line[1:]:
                    raise SystemExit(f'patches/{patch} does not apply to third_party/{lib}/{name}, line {f[2] + 1}: '
                                     'another version of the submodule?')
                f[2] += 1
            if line[0] != '-':
                f[1].append(line[1:])
    for f in sorted(p for p in src.rglob('*') if p.is_file() and p.suffix in ('.c', '.h')):
        files.setdefault(f.relative_to(src).as_posix(), None)
    for name, f in files.items():
        data = ((src / name).read_bytes() if f is None else
                ('\n'.join(f[1] + f[0][f[2]:]) + '\n').encode('latin-1'))
        out = dst / name
        if not out.is_file() or out.read_bytes() != data:   # an unchanged file keeps its time: not built again
            out.parent.mkdir(parents=True, exist_ok=True)
            out.write_bytes(data)
    return dst


def version():
    for line in (SRC / 'cic/cpl_paths.h').read_text().splitlines():
        if line.startswith('#define CPL_VERSION'):
            ver = line.split('"')[1]
            if not re.fullmatch(r'\d{4}\.\d{1,2}\.\d{1,2}', ver):
                raise SystemExit(f'CPL_VERSION {ver!r} is not a date YYYY.M.D')
            return ver
    raise SystemExit('CPL_VERSION not found')


def fnv1a(data):
    h = 2166136261
    for c in data:
        h = ((h ^ c) * 16777619) & 0xffffffff
    return h


def git_bash():
    """bash of Git for Windows (plain "bash" may be WSL's); elsewhere bash."""
    if os.name != 'nt':
        return 'bash'
    g = shutil.which('git')   # <Git>/cmd, <Git>/bin, <Git>/mingw64/bin or <Git>/ucrt64/bin
    roots = list(Path(g).resolve().parents) if g else []
    roots += [Path(os.environ[k]) / d for k, d in (('ProgramFiles', 'Git'), ('ProgramFiles(x86)', 'Git'),
                                                   ('LOCALAPPDATA', 'Programs/Git')) if os.environ.get(k)]
    for c in (d / 'bin/bash.exe' for d in roots + [Path('C:/Program Files/Git')]):
        if c.is_file():
            return str(c)
    raise SystemExit('Git for Windows bash not found (needed for com/c64avc/scripts/dsp_build.sh)')


def run_dsp_build(image):
    """Run dsp_build.sh for a DSP image; its exit status. On Windows its output is kept back, and the end of it shown
    when it fails."""
    if os.name != 'nt':
        env = dict(os.environ, BUILD=str(DSP_BUILD), IMAGE=image)
        return subprocess.run([git_bash(), str(DSP / 'scripts/dsp_build.sh')], cwd=DSP, env=env).returncode
    env = dict(os.environ, BUILD=str(DSP_BUILD), IMAGE=image, PYTHON=sys.executable)
    for k in ('BUILD', 'PYTHON', 'TI_CGT', 'STOCK_IMAGE', f'STOCK_IMAGE_{image}', 'RTS_HELPERS'):
        if env.get(k):
            env[k] = Path(env[k]).as_posix()
    r = subprocess.run([git_bash(), (DSP / 'scripts/dsp_build.sh').as_posix()], cwd=DSP, env=env,
                       capture_output=True, text=True, errors='replace')
    if r.returncode != 0:
        print(r.stdout[-4000:], r.stderr[-4000:], sep='\n', flush=True)
    return r.returncode


def sha256(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()


def blob_inputs(image):
    """SHA-256 over all that decides a decoder blob: com/c64avc's sources and scripts, the TI compiler, the image, its
    stock file and dsp_build.sh's flags. Contents only: dates and paths outside the repo do not count."""
    if not os.environ.get('TI_CGT'):
        raise SystemExit('set TI_CGT to the TI C6000 7.4.24 compiler (or use --no-blob)')
    cgt = Path(os.environ['TI_CGT'])
    lines = [f'IMAGE={image}'] + [f'{v}={os.environ.get(v, "")}' for v in ('INT_THRESHOLD', 'EXTRA_CFLAGS')]
    for base, subs in ((DSP, ('src', 'shim', 'scripts')), (cgt, ('bin', 'include', 'lib'))):
        for f in sorted(f for sub in subs for f in (base / sub).rglob('*')):
            if f.is_file() and '__pycache__' not in f.parts:
                lines.append(f'{f.relative_to(base).as_posix()} {sha256(f)}')
    stock = os.environ.get(f'STOCK_IMAGE_{image}') or os.environ.get('STOCK_IMAGE')
    for name, f in (('stock', stock), ('RTS_HELPERS', os.environ.get('RTS_HELPERS'))):
        lines.append(f'{name} {sha256(Path(f)) if f and Path(f).is_file() else f}')
    return hashlib.sha256('\n'.join(lines).encode()).hexdigest()


def h264_blob(image='2356132'):
    """com/c64avc's blob for a DSP image in the file format dspload reads. Built again unless blob.sha256, written after
    the last build here, has the hash of today's inputs and of the blob and map that are there."""
    d = 'dsp-c64avc' if image == '2356132' else f'dsp-{image}-c64avc'
    blob, bmap, stamp = (DSP_BUILD / d / f for f in ('blob.bin', 'blob.map', 'blob.sha256'))
    inputs = blob_inputs(image)
    state = lambda: f'inputs {inputs}\nblob.bin {sha256(blob)}\nblob.map {sha256(bmap)}\n'
    if all(f.is_file() for f in (blob, bmap, stamp)) and stamp.read_text() == state():
        print(f'== dsp-c64avc ({image}): unchanged (inputs {inputs[:12]}), not rebuilt', flush=True)
    else:
        print(f'== dsp-c64avc ({image}, scripts/dsp_build.sh)', flush=True)
        stamp.unlink(missing_ok=True)      # a build that fails leaves no stamp
        if run_dsp_build(image) != 0:
            raise SystemExit('dsp-c64avc build failed (or use --no-blob for a stick without the H.264 blob)')
        if not blob.exists() or not bmap.exists():
            raise SystemExit(f'H.264 blob missing: {blob} / {bmap} (or use --no-blob)')
        stamp.write_text(state())
    data = blob.read_bytes()
    w = lambda off: struct.unpack_from('<I', data, off)[0]
    if len(data) < 0x24 or len(data) % 4 or w(0) != BLOB_HDR_MAGIC:
        raise SystemExit(f'{blob}: no AVCB blob header')
    if w(4) not in BLOB_HDR_VERSIONS:
        raise SystemExit(f'{blob}: header version {w(4)}, dspload knows {BLOB_HDR_VERSIONS}: '
                         'update BH_VER_MAX there and BLOB_HDR_VERSIONS here')
    addr = w(0x1c) - len(data)        # the image is trimmed at blob_end (+0x1c)
    m = re.search(r'ENTRY POINT SYMBOL: "_blob_header"\s+address: ([0-9a-fA-F]+)', bmap.read_text())
    if not m or int(m[1], 16) != addr:
        raise SystemExit(f'{blob}: blob_end - length = 0x{addr:08x}, but {bmap} gives '
                         f'{"0x" + m[1] if m else "no _blob_header"} (blob.bin stale or not trimmed at blob_end)')
    for off in (0x0c, 0x10, 0x14, 0x18):          # table and originals pointers lie in the blob
        if not addr <= w(off) < addr + len(data):
            raise SystemExit(f'{blob}: header +0x{off:x} = 0x{w(off):08x} outside the blob')
    info = f'0x{addr:08x}..0x{addr + len(data):08x}, {len(data)} bytes, header v{w(4)}, fnv 0x{fnv1a(data):08x}'
    return struct.pack('<5I', BLOB_FILE_MAGIC, BLOB_FILE_FORMAT, addr, len(data), fnv1a(data)) + data, info


def windows_path_marks(d):
    """Regular expressions (bytes, for lower-case data) of the ways a Windows directory can be written in a binary:
    C:\\dir (also with doubled backslashes), C:/dir, /cygdrive/c/dir, Git Bash's /c/dir, and each as gcc 3.3 mangles it
    (every character a symbol cannot have -> _)."""
    drive, tail = d.drive, d.as_posix()[len(d.drive):]
    if not tail.strip('/'):   # a drive's root: names nothing
        return set()
    forms = [d.as_posix()]
    if re.fullmatch('[A-Za-z]:', drive):
        forms += [f'/cygdrive/{drive[0]}{tail}', f'/{drive[0]}{tail}']
    marks = set()
    for form in forms:
        for enc in ('utf-8', 'mbcs'):   # mbcs: the ANSI code page, which the Cygwin tools use
            raw = form.encode(enc, 'replace').lower()
            marks.add(rb'[\\/]+'.join(re.escape(part) for part in re.split(b'/+', raw)))
            # not inside a longer word: a short directory (_d_out) would be found in ordinary names
            marks.add(rb'(?<![a-z0-9])' + re.escape(re.sub(rb'[^a-z0-9_.$]', b'_', raw)))
    return marks


def check_no_host_paths(usb, out):
    """Stop if a file on the stick names a directory of the build machine (home, the repo, the build output) as text
    or as gcc 3.3's mangled anonymous-namespace form (/ -> _). The compiler is passed relative paths so none get in.
    On Windows in any case and in each of the forms of windows_path_marks."""
    dirs = (Path.home(), REPO, out.resolve())
    if os.name == 'nt':
        find = re.compile(b'|'.join(sorted(set().union(*map(windows_path_marks, dirs)))))
        found = lambda data: sorted(set(find.findall(data.lower())))
    else:
        marks = sorted({m for d in dirs for m in (str(d).encode(), str(d).replace('/', '_').encode())})
        found = lambda data: [m for m in marks if m in data]
    bad = []
    for f in sorted(usb.rglob('*')):
        if f.is_file():
            bad += [f'{f.relative_to(usb).as_posix()}: {m.decode(errors="replace")}' for m in found(f.read_bytes())]
    if bad:
        raise SystemExit('host paths on the stick:\n  ' + '\n  '.join(bad))


def exe(name):
    return name + '.exe' if os.name == 'nt' else name


class Tool:
    def __init__(self):
        if 'QNX_HOST' not in os.environ or 'QNX_TARGET' not in os.environ:
            raise SystemExit('set QNX_HOST and QNX_TARGET to the QNX 6.3.0 SP3 toolchain')
        self.host = Path(os.environ['QNX_HOST'])
        self.target = Path(os.environ['QNX_TARGET'])
        self.bin = self.host / 'usr/bin'
        if not (self.bin / exe('ntosh-gcc-3.3.5')).exists():
            raise SystemExit(f'QNX SH toolchain not found in {self.bin}')
        self.env = os.environ.copy()
        self.env['PATH'] = str(self.bin) + os.pathsep + self.env['PATH']

    def run(self, tool, args):
        cmd = [str(self.bin / exe(tool))] + [str(a) for a in args]
        for _ in range(10):  # the old cygwin toolchain fails transiently on fork
            r = subprocess.run(cmd, env=self.env, cwd=ROOT, capture_output=True, text=True)
            if r.returncode == 0:
                return r.stdout + r.stderr
            if not any(k in r.stderr for k in ('fork', 'heap allocated', 'died')):
                break
            time.sleep(0.3)
        raise SystemExit(f'FAILED: {" ".join(cmd)}\n{r.stdout}{r.stderr}')


def stub_lib(t, out, soname, names):
    """Link-only shared object exporting `names` (the real library is on the car)."""
    asm = out / (soname + '.s')
    asm.write_text('.text\n.align 2\n' + ''.join(
        f'.global {n}\n.type {n},@function\n{n}:\n .long 0\n' for n in sorted(names)))
    t.run('ntosh-as', ['-little', '-o', out / (soname + '.o'), asm])
    t.run('ntosh-ld', ['-EL', '-shared', '-soname', soname, '-o', out / soname, out / (soname + '.o')])
    return out / soname


def compile_all(t, srcs, obj, flags, deps=()):
    """deps: headers outside the sources' own trees that every object depends on (a change rebuilds them all)."""
    obj.mkdir(parents=True, exist_ok=True)
    newest_dep = max((d.stat().st_mtime for d in deps), default=0)
    # Objects made with other flags (or paths) are rebuilt: a stamp per command line, written once they are all built.
    stamp = obj / ('.flags-' + hashlib.sha256('\0'.join(map(str, flags)).encode()).hexdigest()[:16])
    objs = []
    for f in srcs:
        # mbed TLS and libcarplay have files of the same name in different directories
        o = obj / (f.parent.name + '_' + f.stem + '.o')
        if (not stamp.exists() or not o.exists() or o.stat().st_mtime < max(f.stat().st_mtime, newest_dep)
                or f.is_relative_to(ROOT)):
            t.run('ntosh-gcc-3.3.5', flags + ['-c', rel(f), '-o', o])
        objs.append(o)
    stamp.touch()
    return objs


# gcc calls these helpers with its own register rules (sfuncs: r0 / r1 and more survive the call). Imported, the call can
# go through HmiMain's PLT stub, which clobbers r0 and r1: when HmiMain imports the same helper and gives it a PLT address
# (an undefined dynsym entry with a value), the linker binds our GOT slot to that stub. On B1107-501-1121A this happens
# for __sdivsi3_i4 and crashes HmiMain when r0 is overwritten with the stub's literal. So they are linked in from libgcc,
# and the build fails if one is imported.
SFUNC_MEMBERS = ('_sdivsi3_i4.o', '_udivsi3_i4.o', '_movstr_i4.o')
SFUNCS = ('__sdivsi3_i4', '__udivsi3_i4', '__sdivsi3', '__udivsi3', '__movstr', '__movmem', '__ashrsi3', '__ashlsi3',
          '__lshrsi3', '__ic_invalidate', '__set_fpscr')


def libgcc_sfuncs(t, b):
    lib = t.host / 'usr/lib/gcc-lib/sh-unknown-nto-qnx6.3.0/3.3.5/pic/libgcc.a'
    d = b / 'obj/libgcc'
    d.mkdir(parents=True, exist_ok=True)
    out = []
    for m in SFUNC_MEMBERS:
        r = subprocess.run([str(t.bin / exe('ntosh-ar')), 'p', str(lib), m], env=t.env, capture_output=True)
        if r.returncode != 0 or not r.stdout:
            raise SystemExit(f'ntosh-ar p {lib} {m}: {r.stderr.decode()}')
        (d / m).write_bytes(r.stdout)
        out.append(d / m)
    return out


def check_no_imported_sfuncs(lib):
    """Dynamic symbols of lib: none of the sfunc helpers may be undefined (read here: no tool names the GOT binding)."""
    d = lib.read_bytes()
    ph, = struct.unpack_from('<I', d, 28)
    n, = struct.unpack_from('<H', d, 44)
    segs = [struct.unpack_from('<8I', d, ph + 32 * i) for i in range(n)]
    off = lambda a: next(o + a - v for t, o, v, _, f, *_r in segs if t == 1 and v <= a < v + f)
    dyn = next(s for s in segs if s[0] == 2)
    tab = {}
    for i in range(0, dyn[4], 8):
        tag, val = struct.unpack_from('<iI', d, dyn[1] + i)
        tab.setdefault(tag, val)
    count = struct.unpack_from('<I', d, off(tab[4]) + 4)[0]
    bad = []
    for i in range(count):
        name, value, size, info, other, shndx = struct.unpack_from('<IIIBBH', d, off(tab[6]) + 16 * i)
        if name and shndx == 0:
            o = off(tab[5]) + name
            s = d[o:d.index(b'\0', o)].decode('latin1')
            if any(s.startswith(p) for p in SFUNCS):
                bad.append(s)
    if bad:
        raise SystemExit(f'{lib.name}: imports libgcc sfunc helpers {bad}: another module\'s PLT stub could clobber r0/r1 '
                         '(see SFUNC_MEMBERS in tools/build.py)')


def build_libcicplay(t, b, mbedtls):
    common = ['-m4', '-ml', '-D_QNX_SOURCE', '-fPIC', '-Os', '-Wall',
              '-I' + rel(SRC / 'cic'), '-I' + rel(mbedtls / 'include'),
              '-DMBEDTLS_USER_CONFIG_FILE=<mbedtls_user_config.h>']
    # mbed TLS with SH-4 assembly for the bignum core loops (mbedtls_bn_sh4.S), applied to a copy so aa/ stays untouched.
    mbedtls_p = patched_tree(b, 'mbedtls', 'mbedtls-3.6.7-sh4.patch', src=mbedtls)
    mbed_srcs = [f for f in sorted((mbedtls_p / 'library').glob('*.c'))
                 if f.name not in ('net_sockets.c', 'timing.c')]
    objs = compile_all(t, mbed_srcs, b / 'obj/mbedtls',
                       ['-std=c99', '-DMBEDTLS_SH4_ASM'] + common + ['-I' + rel(mbedtls_p / 'library')],
                       deps=[SRC / 'cic/mbedtls_user_config.h', SRC / 'cic/mbedtls_bn_sh4.h'])
    # The network is our own (QNX 6.3 for SH has no CDC NCM driver and no IPv6):
    # lwIP + src/net on the NCM pipes, under ap_net_lwip.c.
    lwip = ROOT / 'third_party/lwip'
    lwip_inc = ['-I' + rel(SRC / 'lwip_port'), '-I' + rel(lwip / 'src/include')]
    lwip_srcs = third_party_sources('lwip') + [SRC / 'lwip_port/sys_arch.c']
    # gcc 3.3.5 warns of a type-punned void ** in tcpip.c's mailbox loop.
    objs += compile_all(t, lwip_srcs, b / 'obj/lwip',
                        ['-std=gnu99', '-fno-strict-aliasing', '-I' + rel(SRC / 'common')]
                        + lwip_inc + common)
    # FAAD2, AAC-LC and AAC-ELD only (ELD_DEC: our patch, on a copy), in float: on the SH4's FPU it runs about half the
    # instructions of its fixed-point build.
    # -O2 with inlining: decoded for every 21 ms of media; not -fomit-frame-pointer, with which this gcc can use wrong
    # stack slots. NDEBUG: an assert would take HmiMain down.
    # The second patch has its filterbank, Huffman decoding, dequantisation and 16 bit output done by src/cic/aac_fb.c and
    # aac_spectrum.c, with SH4 assembly below.
    faad = patched_tree(b, 'faad2', 'faad2-2.11.4-aac-eld.patch', 'faad2-2.11.4-sh4.patch')
    faad_srcs = [faad / f.relative_to(ROOT / 'third_party/faad2') for f in third_party_sources('faad2')]
    objs += compile_all(t, faad_srcs, b / 'obj/faad2',
                        ['-std=gnu99', '-m4', '-ml', '-D_QNX_SOURCE', '-fPIC', '-O2',
                         '-finline-functions', '-finline-limit=2000', '-Wall', '-Wno-unused-function',
                         '-DLC_ONLY_DECODER', '-DELD_DEC', '-DDISABLE_SBR', '-DHAVE_INTTYPES_H=1', '-DHAVE_STRING_H=1',
                         '-DNDEBUG'] + package_version_flags(b, '2.11.4')
                        + ['-I' + rel(faad / 'include'), '-I' + rel(faad / 'libfaad'), '-I' + rel(SRC / 'cic')],
                        deps=sorted((faad / 'libfaad').glob('*.h')) + [SRC / 'cic/aac_fb.h', SRC / 'cic/aac_spectrum.h'])
    # libopus (decoder and encoder, mono voice) in fixed point: deterministic and byte-for-byte
    # reproducible against a host build. The float build takes more stack and heap and has no exact
    # reference. Never -fomit-frame-pointer: silk_burg_modified_c
    # then writes through a wrong pointer. HAVE_LRINTF only silences a #warning. Its asserts are off
    # unless ENABLE_ASSERTIONS. OPUS_SH4_ASM: the SH-4 assembly in celt/sh4 and silk/sh4, the same
    # output bit for bit in about 35 % fewer instructions.
    opus = ROOT / 'third_party/opus'
    opus_srcs = []
    for d in ('src', 'celt', 'silk', 'silk/fixed'):
        opus_srcs += sorted((opus / d).glob('*.c'))
    objs += compile_all(t, opus_srcs, b / 'obj/opus',
                        ['-std=gnu99', '-m4', '-ml', '-D_QNX_SOURCE', '-fPIC', '-O2', '-Wall', '-DOPUS_BUILD',
                         '-DFIXED_POINT', '-DDISABLE_FLOAT_API', '-DVAR_ARRAYS', '-DHAVE_LRINTF']
                        + package_version_flags(b, '1.5.2')
                        + ['-DOPUS_SH4_ASM']
                        + ['-I' + rel(opus / d) for d in ('', 'include', 'celt', 'silk', 'silk/fixed')])
    objs += compile_all(t, [opus / 'celt/sh4/celt_sh4.S', opus / 'silk/sh4/silk_sh4.S'], b / 'obj/opus',
                        ['-m4', '-ml', '-fPIC'])
    lib_flags = ['-std=gnu99', '-I' + rel(SRC / 'common'), '-I' + rel(SRC),
                 '-I' + rel(ROOT / 'third_party/monocypher/src'), '-I' + rel(ROOT / 'third_party/monocypher/src/optional'),
                 '-I' + rel(faad / 'include'),
                 '-I' + rel(opus / 'include')] + lwip_inc + common
    fast_flags = ['-O2' if f == '-Os' else f for f in lib_flags] + ['-finline-functions', '-fomit-frame-pointer']
    # Audio and video ChaCha20-Poly1305 run on every packet. Stream AEAD goes
    # through ap_chacha_aead.c and the hand-written SH4 assembly kernels below
    # (ap_chacha_sh4.h); monocypher stays for X25519/Ed25519 and keeps
    # -finline-functions -fomit-frame-pointer so gcc 3.3.5 inlines its helpers.
    # Windows only: without -finline-functions (the rest stays), with which the
    # Windows gcc 3.3.5 stops with an internal error in blake2b_compress.
    monocypher = ROOT / 'third_party/monocypher/src/monocypher.c'
    fast_srcs = {SRC / 'airplay/ap_crypto.c', SRC / 'airplay/ap_chacha_aead.c', monocypher}
    lib_srcs = []
    for d in ('common', 'mfi', 'iap2', 'airplay', 'wired', 'net', 'bt', 'wireless', 'cic'):
        lib_srcs += sorted((SRC / d).glob('*.c'))
    lib_srcs += third_party_sources('monocypher')
    objs += compile_all(t, [f for f in lib_srcs if f not in fast_srcs], b / 'obj/cicplay', lib_flags)
    # playfair (FairPlay v3, screen mirroring) reads its byte buffers through uint32_t pointers: no strict aliasing.
    objs += compile_all(t, third_party_sources('playfair'), b / 'obj/playfair', lib_flags + ['-fno-strict-aliasing'])
    objs += compile_all(t, sorted(fast_srcs - {monocypher}), b / 'obj/cicplay', fast_flags)
    objs += compile_all(t, [monocypher], b / 'obj/cicplay',
                        [f for f in fast_flags if not (os.name == 'nt' and f == '-finline-functions')])
    # Hand-written SH4 ChaCha20 / Poly1305 kernels (leaf functions, PIC), verified
    # against RFC 8439 and carry/alignment vectors in the SH4 ISA interpreter.
    asm_srcs = [SRC / 'airplay/ap_chacha20_sh4.S', SRC / 'airplay/ap_poly1305_sh4.S']
    asm_objs = compile_all(t, asm_srcs, b / 'obj/cicplay', ['-m4', '-ml', '-fPIC'])
    r = subprocess.run([sys.executable, str(ROOT / 'tools/verify_sh4_chacha.py'),
                        '--chacha', str(asm_objs[0]), '--poly', str(asm_objs[1])],
                       capture_output=True, text=True)
    if r.returncode != 0:
        raise SystemExit(f'SH4 ChaCha/Poly verification failed:\n{r.stdout}{r.stderr}')
    objs += asm_objs
    # AAC, the echo canceller (its library replacements: aec_sse_<name>_sh4.S), and mbed TLS bignum core: leaf/local-call
    # PIC, no relocations.
    objs += compile_all(t, [SRC / 'cic' / f for f in ('aac_fb_sh4.S', 'aac_spectrum_sh4.S', 'aec_fast_sh4.S',
                                                      'mbedtls_bn_sh4.S')]
                        + sorted((SRC / 'cic').glob('aec_sse_*_sh4.S')),
                        b / 'obj/cicplay', ['-m4', '-ml', '-fPIC'])
    hmi_o = b / 'obj/cicplay/plugin_cpl_hmi.o'
    t.run('ntosh-g++-3.3.5', ['-m4', '-ml', '-D_QNX_SOURCE', '-fPIC', '-Os', '-fno-exceptions', '-fno-rtti',
                              '-I' + rel(SRC / 'cic'), '-I' + rel(SRC / 'plugin'),
                              '-c', rel(SRC / 'plugin/cpl_hmi.cpp'), '-o', hmi_o])
    objs.append(hmi_o)
    objs += libgcc_sfuncs(t, b)
    lib = b / 'libcicplay.so'
    # -Bsymbolic: our calls stay inside the library. lwIP's names (sys_init,
    # mem_malloc, netif_add, ...) are not prefixed, and HmiMain or a library it
    # loaded first could have one of the same name. No -lsocket: every socket
    # is lwIP's, so the library needs nothing of the OS's network stack.
    t.run('ntosh-gcc-3.3.5', ['-m4', '-ml', '-shared', '-Wl,-z,defs', '-Wl,-Bsymbolic',
                              '-Wl,-soname,libcicplay.so',
                              '-o', lib] + objs + ['-lusbdi', '-lm', '-lc'])
    t.run('ntosh-strip', ['--strip-unneeded', lib])
    check_no_imported_sfuncs(lib)
    return lib


def build_plugin(t, b):
    stubs = b / 'stubs'
    stubs.mkdir(parents=True, exist_ok=True)
    o = b / 'CPPlugin.o'
    t.run('ntosh-g++-3.3.5', ['-m4', '-ml', '-fPIC', '-Os', '-fno-exceptions', '-fno-rtti', '-fcheck-new',
                              '-I' + rel(SRC / 'cic'), '-c', rel(SRC / 'plugin/CPPlugin.cpp'), '-o', o])
    libs = []
    for p in json.loads((ROOT / 'tools/link_providers.json').read_text()):
        if p['soname'] == 'libc.so.2':
            continue
        libs.append(stub_lib(t, stubs, p['soname'], set(p['symbols'])))
    libs += [t.target / 'shle/lib/libc.so.2',
             t.host / 'usr/lib/gcc-lib/sh-unknown-nto-qnx6.3.0/3.3.5/pic/libgcc.a']
    out = b / 'CPPlugin.so'
    t.run('ntosh-ld', ['-EL', '-shared', '-soname', 'CPPlugin.so', '-z', 'defs', '-o', out, o] + libs)
    # As libcicplay.so: HmiMain's loader needs only the dynamic symbols (pluginAppInfo and the imports).
    t.run('ntosh-strip', ['--strip-unneeded', out])
    # libc.so.2 exports the sfuncs and comes before libgcc.a, so an import would bind to HmiMain's PLT stub on B1107-501-1121A.
    check_no_imported_sfuncs(out)
    return out


def build_auxsrc(t, b):
    o = b / 'auxsrc.o'
    t.run('ntosh-gcc-3.3.5', ['-m4', '-ml', '-std=gnu99', '-D_QNX_SOURCE', '-Os', '-Wall', '-fno-strict-aliasing',
                              '-I' + rel(SRC / 'cic'), '-I' + rel(SRC / 'auxsrc'), '-c', rel(SRC / 'auxsrc/auxsrc.c'),
                              '-o', o])
    out = b / 'auxsrc'
    t.run('ntosh-gcc-3.3.5', ['-m4', '-ml', o, '-o', out])
    t.run('ntosh-strip', [out])
    return out


# src/dsp/: CarPlay's DM642 feeder (cicaalive) and DSP image patcher (dspload). AAPlugin's code with our changes
# (PolyForm Noncommercial 1.0.0, src/dsp/LICENSE.md and NOTICE.md), built with AAPlugin's flags.
DSP_SRC = SRC / 'dsp'
# Realtek's RTL8821CU firmware from linux-firmware, unmodified (LICENCE.rtlwifi-firmware.txt beside it): the stick's
# CPL/fw/, which the wireless code loads from /mnt/hbdebug/cpl/fw.
REALTEK_FW = REPO / 'com/wireless/realtek'
REALTEK_FW_FILES = ('rtl8821c_config.bin', 'rtl8821c_fw.bin', 'rtw8821c_fw.bin')


def build_cicaalive(t, b):
    stubs = b / 'stubs'
    stubs.mkdir(exist_ok=True)
    names = json.loads((DSP_SRC / 'libdspipc_symbols.json').read_text())
    dspipc = stub_lib(t, stubs, 'libdspipc.so', names)
    o = b / 'cicaalive.o'
    t.run('ntosh-gcc-3.3.5', ['-m4', '-ml', '-std=gnu99', '-D_QNX_SOURCE', '-Os', '-Wall',
                              '-I' + rel(DSP_SRC / 'include'), '-c', rel(DSP_SRC / 'cicaalive/cicaalive.c'), '-o', o])
    out = b / 'cicaalive'
    t.run('ntosh-gcc-3.3.5', ['-m4', '-ml', o, dspipc, '-o', out])
    t.run('ntosh-strip', [out])
    return out


def build_dspload(t, b):
    o = b / 'dspload.o'
    t.run('ntosh-gcc-3.3.5', ['-m4', '-ml', '-std=c99', '-D_QNX_SOURCE', '-Os', '-Wall',
                              '-I' + rel(DSP_SRC / 'include'), '-c', rel(DSP_SRC / 'dspload/dspload.c'), '-o', o])
    out = b / 'dspload'
    t.run('ntosh-gcc-3.3.5', ['-m4', '-ml', o, '-o', out])
    t.run('ntosh-strip', [out])
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', default=str(ROOT / 'out'))
    ap.add_argument('--no-blob', action='store_true', help='stick without the H.264 DSP blobs (CPL/h264blob*.bin)')
    args = ap.parse_args()
    out = Path(args.out)
    b = out / 'build'
    b.mkdir(parents=True, exist_ok=True)
    mbedtls = Path(os.environ.get('MBEDTLS_DIR', AA / 'third_party/mbedtls'))
    if not (mbedtls / 'library/ecdsa.c').exists():
        raise SystemExit(f'mbed TLS 3.6 not found at {mbedtls} (set MBEDTLS_DIR)')
    cp_ver = version()
    t = Tool()

    blobs = {} if args.no_blob else {img: h264_blob(img) for img in DSP_IMAGES}

    print('== cpl', cp_ver, flush=True)
    files = {
        'libcicplay.so': build_libcicplay(t, b, mbedtls),
        'CPPlugin.so': build_plugin(t, b),
        'auxsrc': build_auxsrc(t, b),
        'cicaalive': build_cicaalive(t, b),
        'dspload': build_dspload(t, b),
    }

    usb = out / 'usb'
    if usb.exists():
        shutil.rmtree(usb)
    pay = usb / 'CPL'
    pay.mkdir(parents=True)
    for name, path in files.items():
        shutil.copyfile(path, pay / name)
        print(f'  {name:14s} {path.stat().st_size:8d} bytes')
    for name in ('CPPlugin.xml', 'CPPlugin.manifest'):
        shutil.copyfile(SRC / 'plugin' / name, pay / name)

    fw_files = [REALTEK_FW / name for name in REALTEK_FW_FILES]
    missing = [f.name for f in fw_files if not f.is_file()]
    if missing:
        raise SystemExit(f'RTL8821CU firmware missing in {REALTEK_FW}: {", ".join(missing)}')
    (pay / 'fw').mkdir()
    for f in fw_files:
        shutil.copyfile(f, pay / 'fw' / f.name)
    print(f'  fw/            {len(fw_files)} file(s): {", ".join(f.name for f in fw_files)}')

    for img, (blob_bytes, _) in blobs.items():
        fname = 'h264blob.bin' if img == '2356132' else f'h264blob_{img}.bin'
        (pay / fname).write_bytes(blob_bytes)

    # Inputs outside the repo, named by environment variables:
    # MFI_DIR (private MFi identity, optional), ICONS_DIR (OEM exit icons, required).
    mfi = Path(os.environ['MFI_DIR']) if os.environ.get('MFI_DIR') else None
    if mfi and (mfi / 'certificate.p7b').exists() and (mfi / 'identity.pk8').exists():
        (usb / 'MFI').mkdir()
        for name in ('certificate.p7b', 'identity.pk8'):
            shutil.copyfile(mfi / name, usb / 'MFI' / name)
        print('  MFI/           certificate.p7b + identity.pk8 (private: do not publish)')
    else:
        print(f'  MFI/           MISSING: certificate.p7b + identity.pk8 not in MFI_DIR ({mfi or "not set"})')

    icons = Path(os.environ['ICONS_DIR']) if os.environ.get('ICONS_DIR') else None
    icon_files = []
    if icons and icons.is_dir():
        icon_files = sorted(f for f in icons.iterdir()
                            if f.is_file() and not f.name.startswith('.')
                            and (f.suffix.lower() == '.png' or f.name == 'label.txt'))
    if not any(f.suffix.lower() == '.png' for f in icon_files):
        raise SystemExit('no OEM exit icons: set ICONS_DIR (the stick and the zip ship them; '
                         'python3 cpl/tools/make_oem_icon.py --out DIR makes them)')
    (usb / 'ICONS').mkdir()
    for f in icon_files:
        shutil.copyfile(f, usb / 'ICONS' / f.name)
    print(f'  ICONS/         {len(icon_files)} file(s): {", ".join(f.name for f in icon_files)}')

    shutil.copytree(ROOT / 'stick/CPLSET', usb / 'CPLSET')

    (usb / 'VERSION').write_text(cp_ver + '\n')
    cpl_inst = (ROOT / 'installer/cpl_install.sh').read_text()
    (pay / 'install.sh').write_bytes(cpl_inst.replace('\r\n', '\n').encode())
    script = (ROOT / 'installer/copie_scr.plain.sh').read_text().replace('\r\n', '\n')
    (out / 'copie_scr.plain.sh').write_text(script)   # for reading; the stick gets the encoded one
    sys.path.insert(0, str(AA / 'tools'))
    from encdec_sh import transform  # noqa: E402
    (usb / 'copie_scr.sh').write_bytes(transform(script.encode()))

    check_no_host_paths(usb, out)

    # The release zip is the stick without MFI/ (kept in out/usb/ only).
    rel = out / f'cic_cpl-{cp_ver}.zip'
    with zipfile.ZipFile(rel, 'w', zipfile.ZIP_DEFLATED) as z:
        for f in sorted(usb.rglob('*')):
            rel_parts = f.relative_to(usb).parts
            if not f.is_file() or rel_parts[0] == 'MFI':
                continue
            z.write(f, f.relative_to(usb).as_posix())
        z.write(ROOT / 'LICENSE', 'LICENSE')
        z.write(REPO / 'NOTICE', 'NOTICE')
        z.write(SRC / 'dsp/LICENSE.md', 'AAPLUGIN-LICENSE.md')     # cicaalive and dspload are AAPlugin's code
        z.write(SRC / 'dsp/NOTICE.md', 'AAPLUGIN-NOTICE.md')
        z.write(REALTEK_FW / 'LICENCE.rtlwifi-firmware.txt', 'LICENCE.rtlwifi-firmware.txt')

    print(f'== stick: {usb}')
    if blobs:
        for img in DSP_IMAGES:
            label = 'H.264 blob' if img == '2356132' else f'H.264 blob, image {img}'
            print(f'  {label}: {blobs[img][1]}')
    else:
        print('  H.264 blob: none (--no-blob)')
    for f in sorted(usb.rglob('*')):
        if f.is_file():
            print(f'  {f.relative_to(usb).as_posix():28s} {f.stat().st_size:9d}')
    print(f'zip (no MFI/: copy the MFi identity to the stick yourself): {rel}')

    # Standalone CarPlay recovery / uninstall zip (copie_scr.sh + LICENSE).
    rec_plain = (ROOT / 'installer/recovery_copie_scr.plain.sh').read_text().replace('\r\n', '\n').encode()
    rec_dir = out / 'recovery'
    rec_dir.mkdir(parents=True, exist_ok=True)
    (rec_dir / 'copie_scr.plain.sh').write_bytes(rec_plain)
    rec_enc = transform(rec_plain)
    assert transform(rec_enc) == rec_plain
    (rec_dir / 'copie_scr.sh').write_bytes(rec_enc)
    check_no_host_paths(rec_dir, out)
    rec_zip = out / 'cic_cpl-recovery.zip'
    with zipfile.ZipFile(rec_zip, 'w', zipfile.ZIP_DEFLATED) as z:
        z.write(rec_dir / 'copie_scr.sh', 'copie_scr.sh')
        z.write(ROOT / 'LICENSE', 'LICENSE')
    print(f'recovery zip: {rec_zip}')


if __name__ == '__main__':
    sys.exit(main())
