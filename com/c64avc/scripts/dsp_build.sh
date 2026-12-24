#!/usr/bin/env bash
# DSP build of the H.264 blob: the c64avc decoder (src/) behind the shim (shim/), TI CGT 7.4.24 cl6x for
# the plain C64x (DM642), COFF ABI, far data/const (never B14), no RTS beyond the compiler helpers
# (rts_helpers.lib) and shim/c64x/libc_min.c.
# Output: $BUILD/dsp[-<image>]-c64avc/{obj/*.obj, blob.out, blob.map, blob.bin, blob_be.bin}
# TI_CGT: the C6000 code generation tools 7.4.24 (bin/cl6x ...). RTS_HELPERS: the compiler helpers library;
# without it, $BUILD/rts_helpers.lib is made from the CGT's lib/rts6400.lib (only the helpers: any libc or
# start-up reference then fails to link). BUILD: the output directory (default build/ in com/c64avc).
# PYTHON: the Python 3 interpreter (default python3).
set -euo pipefail
ROOT=$(cd "$(dirname "$0")/.." && pwd)
BUILD=${BUILD:-$ROOT/build}
# IMAGE: the DSP image the blob is for (its size). 2356132 = C13 (B1009-500-1019C), output $BUILD/dsp-c64avc;
# 2363004 = C1A (B1107-501-1121A), output $BUILD/dsp-2363004-c64avc, linked at the 2356132 address + 0x4000 (its image
# reaches 0x819f3960; +0x4000 keeps the cache set indices). 2362340 = CIC 1023C's DSP 4.01 (untested on hardware), output
# $BUILD/dsp-2362340-c64avc, at the 2363004 address (its image reaches 0x819f38e0). 2362232 = CIC 1023B's DSP 3.92
# (untested on hardware), output $BUILD/dsp-2362232-c64avc, at the 2363004 address (its image reaches 0x819f3960, as
# 2363004 does). 2026684 = CIC 0947B's DSP of Sep 4 2009 (untested on hardware), output $BUILD/dsp-2026684-c64avc, at
# the 2363004 address (its own data ends at 0x819c7f18 and nothing in it refers higher, up to its main code at
# 0x81ec0000). The values are in shim_image*.h and blob_patch.py.
# STOCK_IMAGE_<IMAGE> (e.g. STOCK_IMAGE_2363004), or STOCK_IMAGE: that image's stock dvd_dm642.bin, if at hand:
# blob_patch.py checks its facts against it. A path given that is not a file stops the build.
IMAGE=${IMAGE:-2356132}
case "$IMAGE" in
2356132) O=$BUILD/dsp-c64avc; ORG=0x819f30e0; ORGLEN=0x0010cf20; IMGP= ;;
2363004) O=$BUILD/dsp-2363004-c64avc; ORG=0x819f70e0; ORGLEN=0x00108f20; IMGP=-DIMG_2363004 ;;
2362340) O=$BUILD/dsp-2362340-c64avc; ORG=0x819f70e0; ORGLEN=0x00108f20; IMGP=-DIMG_2362340 ;;
2362232) O=$BUILD/dsp-2362232-c64avc; ORG=0x819f70e0; ORGLEN=0x00108f20; IMGP=-DIMG_2362232 ;;
2026684) O=$BUILD/dsp-2026684-c64avc; ORG=0x819f70e0; ORGLEN=0x00108f20; IMGP=-DIMG_2026684 ;;
*) echo "dsp_build: unknown IMAGE $IMAGE" >&2; exit 1 ;;
esac
T=${TI_CGT:?dsp_build: set TI_CGT to the TI C6000 code generation tools 7.4.24}
[ -x "$T/bin/cl6x" ] || { echo "dsp_build: no cl6x in $T/bin (set TI_CGT)" >&2; exit 1; }
SV=STOCK_IMAGE_$IMAGE
STOCK=${!SV:-${STOCK_IMAGE:-}}
[ -z "$STOCK" ] || [ -f "$STOCK" ] || { echo "dsp_build: no stock image $STOCK ($SV / STOCK_IMAGE)" >&2; exit 1; }
HELPERS=${RTS_HELPERS:-$BUILD/rts_helpers.lib}
if [ -z "${RTS_HELPERS:-}" ] && [ ! -f "$HELPERS" ]; then
    # integer divide / remainder, struct copy, 64-bit multiply and copy, call and register-save stubs
    mkdir -p "$BUILD"
    hd=$(mktemp -d "$BUILD/rts_helpers.XXXXXX")
    hobjs=(divi.obj divu.obj remi.obj remu.obj strasg.obj memcpy64.obj mpyll.obj call_stub.obj push.obj)
    (cd "$hd" && "$T/bin/ar6x" x "$T/lib/rts6400.lib" "${hobjs[@]}" && "$T/bin/ar6x" a rts_helpers.lib "${hobjs[@]}") \
        > /dev/null || { echo "dsp_build: could not make rts_helpers.lib from $T/lib/rts6400.lib" >&2; exit 1; }
    mv "$hd/rts_helpers.lib" "$HELPERS" && rm -r "$hd"
fi
[ -f "$HELPERS" ] || { echo "dsp_build: no $HELPERS (set RTS_HELPERS)" >&2; exit 1; }
export C6X_C_DIR="$T/include;$T/lib"
mkdir -p "$O/obj"
CF=(-mv6400 -O3 --gcc --abi=coffabi --mem_model:data=far --mem_model:const=far
    -DNDEBUG $IMGP
    --gen_func_subsections=on --interrupt_threshold=${INT_THRESHOLD:-2000}
    -I"$ROOT/src" -I"$ROOT/shim/c64x" -I"$ROOT/shim"
    --obj_directory="$O/obj" --asm_directory="$O/obj" -k ${EXTRA_CFLAGS:-})
SRCS=("$ROOT/src/c64avc_tables.c" "$ROOT/src/c64avc_bitstream.c" "$ROOT/src/c64avc_dpb.c"
      "$ROOT/src/c64avc_qdma.c" "$ROOT/src/c64avc_cabac.c" "$ROOT/src/c64avc_intra.c"
      "$ROOT/src/c64avc_mc.c" "$ROOT/src/c64avc_itrans.c" "$ROOT/src/c64avc_deblk.c"
      "$ROOT/src/c64avc_dec.c"
      "$ROOT/shim/avc_pool.c" "$ROOT/shim/avcd_c64avc.c"
      "$ROOT/shim/c64x/hscale.c" "$ROOT/shim/c64x/yuvpack.c" "$ROOT/shim/c64x/libc_min.c"
      "$ROOT/shim/shim.c" "$ROOT/shim/rgbout.c" "$ROOT/shim/pcim.c" "$ROOT/shim/clkpub.c"
      "$ROOT/shim/blob/blob_init.c" "$ROOT/shim/blob/header.c")
# the hand-written C64x assembly (and any linear assembly / C next to it)
for f in "$ROOT"/src/c64x/*.sa "$ROOT"/src/c64x/*.asm "$ROOT"/src/c64x/*.c; do
    [ -f "$f" ] && SRCS+=("$f")
done
pids=(); fail=0
for s in "${SRCS[@]}"; do
    base=$(basename "$s"); stem="${base%.*}"
    # linear assembly (*.sa): -mh, speculative loads, which its loops are scheduled with
    sf=(); [ "${s##*.}" = sa ] && sf=(-mh)
    ( "$T/bin/cl6x" "${CF[@]}" "${sf[@]}" -c "$s" > "$O/obj/${stem}.log" 2>&1 ) &
    pids+=($!)
    # at most 16 at a time
    if [ ${#pids[@]} -ge 16 ]; then wait "${pids[0]}" || fail=1; pids=("${pids[@]:1}"); fi
done
for p in "${pids[@]}"; do wait "$p" || fail=1; done
for s in "${SRCS[@]}"; do
    base=$(basename "$s"); stem="${base%.*}"
    lg="$O/obj/${stem}.log"
    if grep -q "error" "$lg"; then echo "== $base"; grep -B1 -A2 "error" "$lg" | head -20; fi
done
[ $fail = 0 ] || { echo "compile failed" >&2; exit 1; }
objs=(); for s in "${SRCS[@]}"; do base=$(basename "$s"); objs+=("$O/obj/${base%.*}.obj"); done
LF=(--define=BLOB_ORG=$ORG --define=BLOB_LEN=$ORGLEN)
(cd "$ROOT/shim/blob" && "$T/bin/cl6x" -z "${LF[@]}" "${objs[@]}" blob_c64avc.cmd "$HELPERS" -o "$O/blob.out" \
    -m "$O/blob.map" --warn_sections) > "$O/link.log" 2>&1 || { cat "$O/link.log"; exit 1; }
cat "$O/link.log"
"$T/bin/dis6x" "$O/blob.out" > "$O/blob.dis"
if grep -qE '\bB14\b|SPLOOP' "$O/blob.dis"; then
    echo "ERROR: B14 or SPLOOP found in c64avc blob!" >&2
    grep -E '\bB14\b|SPLOOP' "$O/blob.dis" | head -10 >&2
    exit 1
fi
grep -E '^\.c64avc_hot2|^\.c64avc_l2const|^\.c64avc_hot|^\.c64avc_intra_cold|^\.text|^\.const|^\.bss|^\.far|^\.ipchook' "$O/blob.map" || true
# hex6x has no preprocessor: the ROM range (to the gap's end 0x81ec0000) is put into a copy
sed "s/origin = 0x819f30e0, length = 0x004ccf20/origin = $ORG, length = $(printf '0x%08x' $((0x81ec0000 - ORG)))/" \
    "$ROOT/shim/blob/blob.hex.cmd" > "$O/blob.hex.cmd"
(cd "$O" && "$T/bin/hex6x" "$O/blob.hex.cmd" > hex.log 2>&1) || { cat "$O/hex.log"; exit 1; }
END=$("$T/bin/nm6x" "$O/blob.out" | awk '$3=="_blob_end"{print $1}')
LEN=$(( 0x$END - ORG ))
echo "c64avc blob $ORG..0x$END = $LEN bytes"
"${PYTHON:-python3}" -I "$ROOT/scripts/wordswap.py" "$O/blob.bin" "$O/blob_be.bin" "$LEN"
ls -l "$O/blob.out" "$O/blob.bin" "$O/blob_be.bin"
# the facts the image patch needs (checked against the stock image when it is there)
"${PYTHON:-python3}" -I "$ROOT/scripts/blob_patch.py" --image "$IMAGE" "$O" ${STOCK:+"$STOCK"}
