/* instmenu_build.h: whether CarPlay supports the running HmiMain build, host-testable.
 *
 * The plugin's own test, on the plugin's own list (cpl/src/plugin/iba_profiles.h): a build is supported when one of
 * its build profiles has every fingerprint (iba_firmware.h's anchors, iba_marshal.h's executor code: 32 bytes each,
 * at the profile's address with the profile's bytes) in HmiMain's code. The menu reads that code through its reader
 * of HmiMain's memory; a build the plugin would not find a profile for is one the menu calls unsupported. A build
 * added to iba_profiles.h is supported here with no change. */
#ifndef INSTMENU_BUILD_H
#define INSTMENU_BUILD_H

#include <string.h>
#include "instmenu_core.h"

/* The plugin's headers name their structs the C++ way: these make the names types in C too. */
typedef struct IbaAnchor IbaAnchor;
typedef struct IbaMarshalSig IbaMarshalSig;
typedef struct IbaXlat IbaXlat;
typedef struct IbaSigFix IbaSigFix;
typedef struct IbaLayout IbaLayout;
typedef struct IbaProfile IbaProfile;
#include "iba_firmware.h"
#include "iba_marshal.h"
#include "iba_profiles.h"

#define IM_BUILD_SIG 32 /* bytes in a fingerprint */

/* The fingerprint at base-build address a, as profile p has it: the address it moved to and its bytes there. */
static void im_build_sig(const IbaProfile *p, unsigned long a, const unsigned char *bytes, im_u32 *at,
                         const unsigned char **want) {
    unsigned i;
    *at = (im_u32)a;
    *want = bytes;
    for (i = 0; i < p->nxlat; i++)
        if (p->xlat[i].from == a) { *at = (im_u32)p->xlat[i].to; break; }
    for (i = 0; i < p->nfix; i++)
        if (p->fix[i].from == a) { *want = p->fix[i].bytes; break; }
}

/* 1 if HmiMain has the fingerprint there; 0 if not, or it cannot be read (an address an unknown build does not map).
 * A row the profile maps to 0 is a function the build does not have: nothing to check there, as the plugin does. */
static int im_build_sig_ok(const im_io *io, const IbaProfile *p, unsigned long a, const unsigned char *bytes) {
    unsigned char got[IM_BUILD_SIG];
    const unsigned char *want;
    im_u32 at;
    im_build_sig(p, a, bytes, &at, &want);
    if (!at) return 1;
    return io->rd(io->ctx, at, got, IM_BUILD_SIG) == IM_BUILD_SIG && !memcmp(got, want, IM_BUILD_SIG);
}

/* The first profile whose fingerprints all match the running HmiMain, as the plugin chooses it; 0 for none. */
static const IbaProfile *im_build_profile(const im_io *io) {
    unsigned p, i;
    for (p = 0; p < IBA_N(kIbaProfiles); p++) {
        const IbaProfile *pr = &kIbaProfiles[p];
        int ok = 1;
        for (i = 0; ok && i < IBA_N(kIbaAnchors); i++) ok = im_build_sig_ok(io, pr, kIbaAnchors[i].address, kIbaAnchors[i].bytes);
        for (i = 0; ok && i < IBA_N(kIbaMarshalSigs); i++)
            ok = im_build_sig_ok(io, pr, kIbaMarshalSigs[i].address, kIbaMarshalSigs[i].bytes);
        if (ok) return pr;
    }
    return 0;
}

/* HmiMain loads plugins through this library; a build that does not need it (B1108-520-0835C) cannot load CarPlay
 * whatever is installed: its CIC needs a software update. */
#define IM_PLUGIN_FRAMEWORK "libAppFramework.A.so"

/* 1 if the HmiMain at base can load plugins, 0 if not, an IM_ERR_* if that cannot be read. */
static int im_build_loads_plugins(const im_io *io, im_u32 base) { return im_elf_needs(io, base, IM_PLUGIN_FRAMEWORK); }

/* ---- the build's own name: "CIC_L6[_NNNN]_Release <build> Build <n> - Rev:..." in HmiMain's code or data ---- */

#define IM_BUILD_NAME_MAX 120 /* a longer string is not the build's */
#define IM_BUILD_CHUNK 0x10000u

/* buf: n bytes at a, the start of a "CIC_L"; the name if it is one: printable, "_Release " soon after, 0-terminated. */
static int im_build_name_at(const unsigned char *b, im_u32 n, char *out, unsigned outsz) {
    im_u32 i, rel = 0;
    for (i = 0; i < n && i < IM_BUILD_NAME_MAX; i++) {
        if (!b[i]) break;
        if (b[i] < 0x20 || b[i] > 0x7e) return 0;
        if (!rel && i + 9 <= n && i < 24 && !memcmp(b + i, "_Release ", 9)) rel = 1;
    }
    if (!rel || i == n || i == IM_BUILD_NAME_MAX || b[i]) return 0;
    if (i >= outsz) i = outsz - 1;
    memcpy(out, b, i);
    out[i] = 0;
    return 1;
}

/* n bytes at a into buf: in one read, or, when that does not give them all, page by page, a page that cannot be read
 * left 0xff (not printable, so no name runs through it). The number of bytes read. */
static im_u32 im_build_read(const im_io *io, im_u32 a, unsigned char *buf, im_u32 n) {
    im_u32 p, plen, got = 0;
    if (io->rd(io->ctx, a, buf, n) == (int)n) return n;
    for (p = 0; p < n; p += plen) {
        plen = IM_PAGE - ((a + p) & (IM_PAGE - 1));
        if (plen > n - p) plen = n - p;
        if (io->rd(io->ctx, a + p, buf + p, plen) == (int)plen) got += plen;
        else memset(buf + p, 0xff, plen);
    }
    return got;
}

/* The build's name as HmiMain at base carries it, from the file-backed part of its PT_LOAD segments: IM_OK and the name
 * in out, IM_ERR_SYMBOL if none is there, IM_ERR_READ / IM_ERR_ELF if the headers cannot be read. The name is near the
 * end of the code or the start of the data in every build seen (0835C, 0846A, 0920E, 0947B, 1019C, 1121A, 1123S,
 * 1143A): the segments are searched last first, each from its end, so a few MB are read, not all 15. A 64 KB read
 * that HmiMain's memory does not give whole is read again page by page, as the controller search does: in a car on
 * 1123S the search found no name in memory, while it finds it in the same HmiMain file. */
static int im_build_name(const im_io *io, im_u32 base, char *out, unsigned outsz) {
    static unsigned char buf[IM_BUILD_CHUNK + IM_BUILD_NAME_MAX];
    unsigned char ph[32];
    im_u32 ph0, bias, i;
    unsigned phnum;
    int rc = im_elf_phdrs(io, base, &ph0, &phnum, &bias);
    if (rc != IM_OK) return rc;
    if (!outsz) return IM_ERR_SYMBOL;
    for (i = phnum; i-- > 0;) {
        im_u32 start, end, a;
        if (io->rd(io->ctx, ph0 + 32 * i, ph, 32) != 32) return IM_ERR_READ;
        if (im_le32(ph) != 1) continue;
        start = im_le32(ph + 8) + bias;
        end = start + im_le32(ph + 16);
        for (a = end; a > start;) {
            im_u32 from = a - start > IM_BUILD_CHUNK ? a - IM_BUILD_CHUNK : start, n, j;
            /* IM_BUILD_NAME_MAX past this chunk too: a name across the edge is found whole */
            n = (end - a < IM_BUILD_NAME_MAX ? end - a : IM_BUILD_NAME_MAX) + (a - from);
            if (!im_build_read(io, from, buf, n)) break; /* that part of the segment cannot be read */
            for (j = 0; j < a - from && j + 5 <= n; j++)
                if (buf[j] == 'C' && !memcmp(buf + j, "CIC_L", 5) && im_build_name_at(buf + j, n - j, out, outsz))
                    return IM_OK;
            a = from;
        }
    }
    return IM_ERR_SYMBOL;
}

#endif
