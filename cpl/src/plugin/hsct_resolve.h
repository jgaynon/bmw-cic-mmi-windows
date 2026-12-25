#ifndef HSCT_RESOLVE_H
#define HSCT_RESOLVE_H
/* Runtime resolution of HmiMain's HighSyncConnectionTableExt vptr and entertainment-connection list
 * (CAudioSourceSinkData::entData minus irtData, excluding mute 0x12), replacing per-build hardcoded
 * vptr and ID tables.
 *
 * Neither entData nor irtData has a sentinel row in HmiMain (HmiMain compiles sizeof/16 as a literal),
 * so their exact byte sizes come from HmiMain's mapped ELF dynamic symbol table (walked via _r_debug,
 * matching l1_layer.c's QNX link_map handling) and are cross-checked against dlsym()'s returned pointers.
 * Every failure returns a non-zero HsctErr code so CPPlugin disables source 0x80 cleanly rather than
 * guessing or overrunning a table.
 *
 * Plain C, freestanding (for gcc 3.3.5 C++ SH4 in CPPlugin.cpp and host tests).
 * Uses no integer division/modulo (avoids SH4 libgcc __udivsi3_i4 sfunc imports) and no large struct copies.
 *
 * B1003-500-0947B has neither entData nor irtData: one table, CAudioSourceSinkData::data, holds the same
 * 16-byte rows (its 31 rows are entData's first 31 of B1009-500-1019C, with 0x80; no IRT rows). It is
 * passed as the entertainment table with no IRT table (irt 0, irt_size 0). */

#define HSCT_VTABLE_SYM   "_ZTVN20CPxyConnectionMaster27CHighSyncConnectionTableExtE"
#define HSCT_ENT_DATA_SYM "_ZN20CAudioSourceSinkData7entDataE"
#define HSCT_IRT_DATA_SYM "_ZN20CAudioSourceSinkData7irtDataE"
#define HSCT_DATA_SYM     "_ZN20CAudioSourceSinkData4dataE"   /* B1003-500-0947B: entData's place, no irtData */

enum {
    HSCT_ROW_BYTES      = 16,
    HSCT_MAX_TABLE_ROWS = 256,
    HSCT_MAX_ENT_CONNS  = 256,
    HSCT_CONN_ENT       = 0x80,
    HSCT_CONN_KNOB_MUTE = 0x08,   /* the volume knob pressed with Clamp R on (eSRC_MUTE) */
    HSCT_CONN_MUTE      = 0x12    /* the CIC's audio off (eSRC_AUDIO_OFF: car off / sleep, or the knob with Clamp R off) */
};

enum HsctErr {
    HSCT_OK              = 0,
    HSCT_ERR_ARG         = 1,  /* null pointer or zero capacity */
    HSCT_ERR_NO_MAP      = 2,  /* _r_debug or r_map unavailable */
    HSCT_ERR_NO_SYM      = 3,  /* symbol not found in ELF dynsym at dlsym's address */
    HSCT_ERR_ENT_SIZE    = 4,  /* entData size 0, not 16-byte aligned, or exceeds bound */
    HSCT_ERR_IRT_SIZE    = 5,  /* irtData size 0, not 16-byte aligned, or exceeds bound */
    HSCT_ERR_OVERLAP     = 6,  /* entData and irtData byte ranges overlap */
    HSCT_ERR_BAD_ROW     = 7,  /* row word outside expected u16 / non-zero range */
    HSCT_ERR_OVERFLOW    = 8,  /* filtered entertainment IDs exceed output capacity */
    HSCT_ERR_EMPTY       = 9,  /* zero entertainment IDs remain after filtering */
    HSCT_ERR_NO_ENT_CONN = 10  /* expected 0x80 (AUX IN) missing from filtered list */
};

/* First four fields of QNX's struct link_map (sys/link.h) and glibc's. */
struct HsctLinkMap {
    unsigned long l_addr;
    const char* l_name;
    const void* l_ld;
    const struct HsctLinkMap* l_next;
};
struct HsctRDebug {
    int r_version;
    const struct HsctLinkMap* r_map;
};

#if defined(__LP64__) || defined(_LP64)
typedef struct { long tag; unsigned long val; } HsctElfDyn;
typedef struct {
    unsigned int name;
    unsigned char info;
    unsigned char other;
    unsigned short shndx;
    unsigned long value;
    unsigned long size;
} HsctElfSym;
#else
typedef struct { int tag; unsigned int val; } HsctElfDyn;
typedef struct {
    unsigned int name;
    unsigned int value;
    unsigned int size;
    unsigned char info;
    unsigned char other;
    unsigned short shndx;
} HsctElfSym;
#endif

enum {
    HSCT_DT_NULL   = 0,
    HSCT_DT_HASH   = 4,
    HSCT_DT_STRTAB = 5,
    HSCT_DT_SYMTAB = 6,
    HSCT_DT_STRSZ  = 10,
    HSCT_DT_SYMENT = 11
};

static unsigned int hsct_rd32(const unsigned char* p) {
    return (unsigned int)p[0] | ((unsigned int)p[1] << 8) |
           ((unsigned int)p[2] << 16) | ((unsigned int)p[3] << 24);
}

static int hsct_str_eq_bounded(const char* a, unsigned long max_a, const char* b) {
    unsigned long i = 0;
    for (;;) {
        if (i >= max_a) return 0;
        if (a[i] != b[i]) return 0;
        if (b[i] == 0) return 1;
        ++i;
    }
}

/* Same QNX ET_EXEC vs ET_DYN address rule as l1_layer.c's maddr(): on QNX, HmiMain's l_addr is its
 * load base (0x08040000) while its dynamic pointers and st_value are already absolute (>= l_addr);
 * shared libraries have offsets (< l_addr). */
static unsigned long hsct_maddr(const struct HsctLinkMap* m, unsigned long v) {
    return v < m->l_addr ? m->l_addr + v : v;
}

/* Expected vptr stored in CPxyConnectionMaster+0x890: _ZTV symbol + 8 (Itanium primary vtable). */
static unsigned long hsct_vptr_from_vtable(const void* vtable_sym) {
    unsigned long a = (unsigned long)vtable_sym;
    if (!a || (a & 3UL) != 0) return 0;
    return a + 8UL;
}

/* Finds the ELF st_size of a non-function defined dynamic symbol whose runtime address matches
 * want_addr (returned by dlsym) and whose name matches sym_name. */
static int hsct_elf_sym_size(const struct HsctRDebug* rdbg, const char* sym_name,
                             unsigned long want_addr, unsigned long* out_size) {
    const struct HsctLinkMap* m;
    unsigned mods = 0;
    if (out_size) *out_size = 0;
    if (!sym_name || !sym_name[0] || !want_addr || !out_size) return HSCT_ERR_ARG;
    if (!rdbg || !rdbg->r_map) return HSCT_ERR_NO_MAP;

    for (m = rdbg->r_map; m && mods < 512; m = m->l_next, ++mods) {
        const HsctElfDyn* d = (const HsctElfDyn*)m->l_ld;
        const unsigned int* hash = 0;
        const char* strtab = 0;
        const unsigned char* symtab = 0;
        unsigned long strsz = 0;
        unsigned long syment = sizeof(HsctElfSym);
        unsigned int nchain, i;
        unsigned dn;
        if (!d || ((unsigned long)d & 3UL) != 0 || (m->l_addr & 3UL) != 0) continue;
        for (dn = 0; dn < 256 && d[dn].tag != HSCT_DT_NULL; ++dn) {
            unsigned long v = (unsigned long)d[dn].val;
            switch (d[dn].tag) {
            case HSCT_DT_HASH:
                if (v) {
                    unsigned long a = hsct_maddr(m, v);
                    if ((a & 3UL) == 0) hash = (const unsigned int*)a;
                }
                break;
            case HSCT_DT_STRTAB: if (v) strtab = (const char*)hsct_maddr(m, v); break;
            case HSCT_DT_SYMTAB:
                if (v) {
                    unsigned long a = hsct_maddr(m, v);
                    if ((a & 3UL) == 0) symtab = (const unsigned char*)a;
                }
                break;
            case HSCT_DT_STRSZ:  strsz = v; break;
            case HSCT_DT_SYMENT: syment = v; break;
            default: break;
            }
        }
        if (!hash || !strtab || !symtab || !strsz || syment != sizeof(HsctElfSym)) continue;
        nchain = hash[1];
        if (nchain <= 1u || nchain > 500000u) continue;
        for (i = 1u; i < nchain; ++i) {
            const HsctElfSym* s = (const HsctElfSym*)(symtab + (unsigned long)i * sizeof(HsctElfSym));
            if (s->shndx == 0 || s->value == 0) continue;
            if ((s->info & 0xfu) == 2u) continue; /* STT_FUNC: not a data table */
            if (hsct_maddr(m, (unsigned long)s->value) != want_addr) continue;
            if ((unsigned long)s->name >= strsz) continue;
            if (hsct_str_eq_bounded(strtab + s->name, strsz - (unsigned long)s->name, sym_name)) {
                *out_size = (unsigned long)s->size;
                return HSCT_OK;
            }
        }
    }
    return HSCT_ERR_NO_SYM;
}

static int hsct_row_ok(const unsigned char* row, unsigned int* out_id) {
    unsigned int w0 = hsct_rd32(row);
    unsigned int w1 = hsct_rd32(row + 4);
    unsigned int w2 = hsct_rd32(row + 8);
    unsigned int w3 = hsct_rd32(row + 12);
    if (w0 == 0 || w0 > 0xffffu) return 0;
    if (w1 > 0xffffu || w2 > 0xffffu) return 0;
    if (w3 == 0 || w3 > 0xffffu) return 0;
    *out_id = w0;
    return 1;
}

/* Extracts speaker entertainment connection IDs from CAudioSourceSinkData::entData minus irtData
 * (excluding mute 0x12). Validates row structure and bounds without reading past ent_size or irt_size.
 * irt 0 with irt_size 0: the build has no IRT table (B1003-500-0947B's CAudioSourceSinkData::data);
 * an irtData that exists must still have rows. */
static int hsct_parse_ent_conns(const unsigned char* ent, unsigned long ent_size,
                                const unsigned char* irt, unsigned long irt_size,
                                unsigned short* out_ids, unsigned out_cap, unsigned* out_count) {
    unsigned long ent_rows, irt_rows, i, j, ent_a, irt_a;
    unsigned n = 0;
    int has_ent_conn = 0;
    int no_irt = !irt && irt_size == 0;
    if (out_count) *out_count = 0;
    if (!ent || (!irt && !no_irt) || !out_ids || !out_cap || !out_count) return HSCT_ERR_ARG;

    if (ent_size == 0 || (ent_size & (HSCT_ROW_BYTES - 1UL)) != 0) return HSCT_ERR_ENT_SIZE;
    if (!no_irt && (irt_size == 0 || (irt_size & (HSCT_ROW_BYTES - 1UL)) != 0)) return HSCT_ERR_IRT_SIZE;
    ent_rows = ent_size >> 4;
    irt_rows = irt_size >> 4;
    if (ent_rows > HSCT_MAX_TABLE_ROWS) return HSCT_ERR_ENT_SIZE;
    if (irt_rows > HSCT_MAX_TABLE_ROWS) return HSCT_ERR_IRT_SIZE;

    ent_a = (unsigned long)ent;
    irt_a = (unsigned long)irt;
    if (ent_a + ent_size < ent_a) return HSCT_ERR_ENT_SIZE;
    if (irt_a + irt_size < irt_a) return HSCT_ERR_IRT_SIZE;
    if (ent_a < irt_a + irt_size && irt_a < ent_a + ent_size) return HSCT_ERR_OVERLAP;

    /* Validate all irtData rows first so a corrupt irtData table is never half-accepted. */
    for (j = 0; j < irt_rows; ++j) {
        unsigned int id = 0;
        if (!hsct_row_ok(irt + (j << 4), &id)) return HSCT_ERR_BAD_ROW;
    }

    for (i = 0; i < ent_rows; ++i) {
        unsigned int id = 0;
        int skip = 0;
        if (!hsct_row_ok(ent + (i << 4), &id)) return HSCT_ERR_BAD_ROW;
        if (id == HSCT_CONN_MUTE) continue;
        for (j = 0; j < irt_rows; ++j) {
            if (hsct_rd32(irt + (j << 4)) == id) { skip = 1; break; }
        }
        if (skip) continue;
        for (j = 0; j < n; ++j) {
            if (out_ids[j] == (unsigned short)id) { skip = 1; break; }
        }
        if (skip) continue;
        if (n >= out_cap) return HSCT_ERR_OVERFLOW;
        out_ids[n++] = (unsigned short)id;
        if (id == HSCT_CONN_ENT) has_ent_conn = 1;
    }

    if (n == 0) return HSCT_ERR_EMPTY;
    if (!has_ent_conn) return HSCT_ERR_NO_ENT_CONN;
    *out_count = n;
    return HSCT_OK;
}
#endif
