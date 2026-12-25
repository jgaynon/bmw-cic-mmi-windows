/* PCM to the DRA300's decoder 3 over dspipc (dra300_pcm.h), byte for byte as io-media's
 * mmipc_writer.so does it for WAVE. Addresses below are from disassembly of
 * mmipc_writer.so (W) and libdspipc.so (L). Not run on a car.
 *
 * libdspipc.so is the car's (/lib, both tested CIC builds export the functions used here) and is
 * loaded with dlopen on first open, as voice_qnx.c loads libasound: libcicplay still loads
 * if it is missing. Its callbacks run on its reader threads (one per channel); they only
 * copy and signal under p->lock, and their messages are logged by the caller's thread. */
#include "dra300_pcm.h"

#include <errno.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "cp_log.h"

#define TAG "dra300"

/* ---------------- protocol (W) ---------------- */
#define DRA300_DEV "/dev/dspipc/dra300.0/"   /* W mmipc_initialize 0x14200 */
#define DEC_INDEX 2                          /* decoder3 = gDecoderChannels row 2 (W 0x1e0ce) */
#define CMD_CHANNEL 0x15
#define STREAM_CHANNEL 0x22
#define CHANNEL_PRIO 0x11
#define FBLOCK_AUDIODEC 0xF0
#define OP_REQUEST 2
#define OP_ERROR 0x0F                        /* W mmipc_errorhandle 0x13440 */
#define CMD_SIZE 0x70                        /* W mmipc_sendcommand: always 0x70 bytes */
#define CMD_HDR 0x0C
#define CMD_PAYLOAD_MAX (CMD_SIZE - CMD_HDR - 4)

#define CMD_START 0xA0
#define CMD_PAUSE 0xA2
#define CMD_RESUME 0xA3
#define CMD_STOP 0xA4
#define CMD_TIMEINFO 0xA7
#define CMD_FLUSH 0xA8
#define CMD_PUSHPULL 0xC8
#define CMD_RESETBYTES 0xD0
#define MSG_AUDIO_OUT 0xB0                   /* DSP -> host, W dspipc_CmdMsgCB 0x13580 */

#define CODEC_WAVE 0x50                      /* W AudPrepareStartCmd 0x11d00, media type 0x2000 */
#define PACK_TYPE_WAVE 0x50                  /* W FillPseudoPack 0x12a00 */
#define CODEC_M4A 0x13                       /* W AudPrepareStartCmd, media type 0x800: AAC-LC without ADTS */
#define PACK_TYPE_M4A 0x44                   /* W FillPseudoPack, media type 0x800 */
#define AAC_UNIT_SAMPLES 1024u
#define PACK_HDR DRA300_PACK_HDR
#define BUF_PUSH 0x800                       /* W mmipc_initialize: user+0x21c == 1 */
#define BUF_PULL 0x8000
#define SG_ENTRIES_MAX 7                     /* W process_iov_elements: sends at 7 entries */
#define SG_FLAG_LAST 1                       /* W ReaderTask EOF: the zero buffer's list flag */
#define DRAIN_LEVEL 101                      /* W ReaderTask: done when buffer level < 0x65 */
#define LEVEL_POLL_MS 50
#define BUFFER_BACK_MS 1000                  /* close: wait for buffers, then dspipc_drain */

/* The commands this module may send; anything else is refused before it reaches the channel. */
static const uint16_t k_allowed_cmds[] = {CMD_START,  CMD_PAUSE,    CMD_RESUME,    CMD_STOP,
                                          CMD_TIMEINFO, CMD_FLUSH, CMD_PUSHPULL, CMD_RESETBYTES};

/* ---------------- libdspipc (L) ---------------- */
/* dspipc_alloc fills {shm fd, mapped pointer, memory id} (L 0x12f40); W reserves 0x2c bytes. */
struct dra300_mem {
    int fd;
    void *ptr;
    int id;
    int reserved[8];
};
/* dspipc_senddata's list (L 0x127c0): count, flags (bits 0..1), up to 8 ranges {size,
 * offset, memory id}, sizes and offsets multiples of 4. The buffer-returned callback gets the
 * same layout back (L dspipc_reader_thread 0x13280). */
struct dra300_sg {
    uint32_t count;
    uint32_t flags;
    struct {
        uint32_t size;
        uint32_t offset;
        int32_t mem_id;
    } e[8];
};
/* L dspipc_reader_thread: msg(r4 channel, r5 size, r6 data, r7 user), buf(r4 channel, r5 list, r6 user). */
typedef int (*dra300_msg_cb)(void *ch, unsigned size, const uint8_t *msg, void *user);
typedef int (*dra300_buf_cb)(void *ch, const struct dra300_sg *sg, void *user);

struct dra300_ipc {
    const char *name;
    int (*load)(void);   /* 0, or < 0 (logged) */
    int (*create)(const char *path, void **h);
    int (*destroy)(void *h);                       /* the handle itself, not &h (L 0x123a0) */
    int (*alloc)(void *h, unsigned size, struct dra300_mem *m);
    int (*free)(void *h, struct dra300_mem *m);
    int (*open_command)(void *h, int channel, dra300_msg_cb cb, void *user, void **ch, int prio);
    int (*open_stream)(void *h, int channel, dra300_msg_cb msg, dra300_buf_cb buf, void *user,
                       void **ch, int prio);
    int (*close)(void *ch);
    int (*sendmessage)(void *ch, unsigned size, void *msg);
    int (*senddata)(void *ch, struct dra300_sg *sg);
    int (*drain)(void *ch);
};

#ifdef __QNX__
#include <dlfcn.h>

static struct dra300_ipc g_qnx_ipc;
static pthread_mutex_t g_load_lock = PTHREAD_MUTEX_INITIALIZER;
static int g_load_tried, g_load_ok;

#define DSYM(field, sym)                                                              \
    do {                                                                              \
        g_qnx_ipc.field = (__typeof__(g_qnx_ipc.field))dlsym(h, sym);                 \
        if (!g_qnx_ipc.field) {                                                       \
            LOGE(TAG, "[%s] libdspipc has no %s: no DRA300 audio",                    \
                 dra300_pcm_strerror(DRA300_E_NOLIB), sym);                           \
            goto out;                                                                 \
        }                                                                             \
    } while (0)

static int qnx_load(void)
{
    static const char *const paths[] = {"libdspipc.so", "/lib/libdspipc.so", "/proc/boot/libdspipc.so"};
    void *h = NULL;
    size_t i;
    int ok;
    pthread_mutex_lock(&g_load_lock);
    if (g_load_tried) {
        ok = g_load_ok;
        pthread_mutex_unlock(&g_load_lock);
        return ok ? 0 : DRA300_E_NOLIB;
    }
    g_load_tried = 1;
    for (i = 0; i < sizeof(paths) / sizeof(paths[0]) && !h; i++)
        h = dlopen(paths[i], RTLD_NOW | RTLD_LOCAL);
    if (!h) {
        LOGE(TAG, "[%s] libdspipc.so not found (%s): no DRA300 audio",
             dra300_pcm_strerror(DRA300_E_NOLIB), dlerror());
        goto out;
    }
    LOGI(TAG, "libdspipc loaded as %s", paths[i - 1]);
    DSYM(create, "dspipc_create");
    DSYM(destroy, "dspipc_destroy");
    DSYM(alloc, "dspipc_alloc");
    DSYM(free, "dspipc_free");
    DSYM(open_command, "dspipc_opencommandchannel_prio");
    DSYM(open_stream, "dspipc_openstreamchannel_prio");
    DSYM(close, "dspipc_closechannel");
    DSYM(sendmessage, "dspipc_sendmessage");
    DSYM(senddata, "dspipc_senddata");
    DSYM(drain, "dspipc_drain");
    g_load_ok = 1;
out:
    pthread_mutex_unlock(&g_load_lock);
    return g_load_ok ? 0 : DRA300_E_NOLIB;
}

static struct dra300_ipc g_qnx_ipc = {.name = "libdspipc", .load = qnx_load};
static const struct dra300_ipc *g_ipc = &g_qnx_ipc;

#else /* !__QNX__: the DSP exists only on the CIC; the host test sets g_ipc to its fake */

static int stub_load(void)
{
    LOGE(TAG, "[%s] dspipc exists only on the CIC (host build)", dra300_pcm_strerror(DRA300_E_NOLIB));
    return DRA300_E_NOLIB;
}
static const struct dra300_ipc g_stub_ipc = {.name = "none", .load = stub_load};
static const struct dra300_ipc *g_ipc = &g_stub_ipc;

#endif

/* ---------------- state ---------------- */
#define MSGQ_LEN 32
#define MSG_MAX 0x100                         /* dev-dspipc's largest command message */

struct dsp_msg {
    unsigned size;
    int stream;                               /* 1: on the stream channel */
    uint8_t b[MSG_MAX];
};

struct dra300_pcm {
    const struct dra300_ipc *ipc;
    pthread_mutex_t lock;
    pthread_cond_t cond;
    int rate, channels, bits, frame_bytes, push, reply_ms;
    int aac;                                  /* the session's codec: 0 WAVE, 1 AAC-LC units */
    unsigned buf_size;
    int max_packs;                            /* a buffer goes when it holds this many packs (or is full) */

    void *h, *cmd, *strm;
    struct dra300_mem mem[2];
    int have_mem[2];
    struct dra300_sg sg[2];                   /* list of the buffer being filled */
    uint32_t fill[2];
    int packs[2];                             /* packs in it (several share the last entry beyond SG_ENTRIES_MAX) */
    int busy[2];                              /* with the DSP until its return callback */
    uint32_t busy_bytes[2];                   /* bytes in it when it went */
    uint64_t stream_bytes;                    /* AAC: bytes handed to the DSP since the open: where its range stands */
    int cur;
    int first_pack;                           /* +0xF of the next pack */
    uint64_t disc_bytes;                      /* PCM bytes since start/flush: pack position */
    uint64_t disc_units;                      /* AAC units since start/flush: pack position */
    int broken;
    int paused;

    /* reply wait (W mmipc_sendcommand: user+0x205 flag, +0x218 id) */
    unsigned wait_id;
    int wait_done;
    int waiters;                              /* threads blocked in pthread_cond_timedwait(&p->cond) */
    uint8_t reply_op, reply_code, reply_info;

    struct dra300_pcm_stats st;
    unsigned long stream_msgs, unknown_returns, lost_logged;

    struct dsp_msg q[MSGQ_LEN];
    unsigned q_w, q_r;
};

/* ---------------- small helpers ---------------- */
static void put_le16(uint8_t *b, unsigned v)
{
    b[0] = (uint8_t)v;
    b[1] = (uint8_t)(v >> 8);
}
static unsigned get_le16(const uint8_t *b) { return (unsigned)b[0] | (unsigned)b[1] << 8; }
static uint32_t get_le32(const uint8_t *b)
{
    return (uint32_t)b[0] | (uint32_t)b[1] << 8 | (uint32_t)b[2] << 16 | (uint32_t)b[3] << 24;
}
static void put_le32(uint8_t *b, uint32_t v)
{
    b[0] = (uint8_t)v;
    b[1] = (uint8_t)(v >> 8);
    b[2] = (uint8_t)(v >> 16);
    b[3] = (uint8_t)(v >> 24);
}
static uint32_t get_be32(const uint8_t *b)
{
    return (uint32_t)b[0] << 24 | (uint32_t)b[1] << 16 | (uint32_t)b[2] << 8 | (uint32_t)b[3];
}
static void put_be32(uint8_t *b, uint32_t v)
{
    b[0] = (uint8_t)(v >> 24);
    b[1] = (uint8_t)(v >> 16);
    b[2] = (uint8_t)(v >> 8);
    b[3] = (uint8_t)v;
}

static void deadline_in(struct timespec *t, int ms)
{
    clock_gettime(CLOCK_REALTIME, t);
    t->tv_sec += ms / 1000;
    t->tv_nsec += (long)(ms % 1000) * 1000000L;
    if (t->tv_nsec >= 1000000000L) {
        t->tv_sec++;
        t->tv_nsec -= 1000000000L;
    }
}
static int deadline_passed(const struct timespec *t)
{
    struct timespec n;
    clock_gettime(CLOCK_REALTIME, &n);
    return n.tv_sec > t->tv_sec || (n.tv_sec == t->tv_sec && n.tv_nsec >= t->tv_nsec);
}
static void sleep_ms(int ms)
{
    struct timespec t;
    t.tv_sec = ms / 1000;
    t.tv_nsec = (long)(ms % 1000) * 1000000L;
    nanosleep(&t, NULL);
}

const char *dra300_pcm_strerror(int r)
{
    switch (r) {
    case DRA300_OK: return "dra300.ok";
    case DRA300_NOT_SENT: return "dra300.not_sent_push";
    case DRA300_E_ARG: return "dra300.bad_argument";
    case DRA300_E_FORMAT: return "dra300.format_refused";
    case DRA300_E_NOLIB: return "dra300.no_libdspipc";
    case DRA300_E_IPC: return "dra300.ipc_failed";
    case DRA300_E_TIMEOUT: return "dra300.timeout";
    case DRA300_E_DSP: return "dra300.dsp_error_reply";
    case DRA300_E_REFUSED: return "dra300.command_refused";
    case DRA300_E_BROKEN: return "dra300.session_broken";
    case DRA300_E_NOMEM: return "dra300.no_memory";
    default: return "dra300.unknown";
    }
}

static const char *cmd_name(unsigned id)
{
    switch (id) {
    case CMD_START: return "START";
    case CMD_PAUSE: return "PAUSE";
    case CMD_RESUME: return "RESUME";
    case CMD_STOP: return "STOP";
    case CMD_TIMEINFO: return "REQ_TIMEINFO";
    case CMD_FLUSH: return "FLUSH";
    case CMD_PUSHPULL: return "PUSH_OR_PULL";
    case CMD_RESETBYTES: return "RESET_CONSUMED_BYTES";
    case MSG_AUDIO_OUT: return "AUDIO_OUT";
    default: return "?";
    }
}

/* ---------------- format and codec guard ---------------- */

/* The firmware's wave_dec_setFormat (dra300_SHUP_car1 0x8032ca00) = W CheckWAVValididty 0x12920. */
int dra300_pcm_format_ok(int rate, int channels, int bits)
{
    static const int rates[] = {8000, 11025, 12000, 16000, 22050, 24000, 32000, 44100, 48000};
    size_t i;
    if (channels != 1 && channels != 2)
        return 0;
    if (bits != 8 && bits != 16 && bits != 24 && bits != 32)
        return 0;
    for (i = 0; i < sizeof(rates) / sizeof(rates[0]); i++)
        if (rate == rates[i])
            return 1;
    return 0;
}

/* The sample-rate index a 0x44 pack carries (W GetM4ASampleRateIndex 0x125a0), or -1: only what CarPlay sends. */
static int aac_rate_index(int rate) { return rate == 48000 ? 3 : rate == 44100 ? 4 : -1; }

int dra300_aac_format_ok(int rate, int channels) { return channels == 2 && aac_rate_index(rate) >= 0; }

static int cmd_allowed(unsigned id)
{
    size_t i;
    for (i = 0; i < sizeof(k_allowed_cmds) / sizeof(k_allowed_cmds[0]); i++)
        if (id == k_allowed_cmds[i])
            return 1;
    return 0;
}

/* Header, payload, zero padding to 4, then the sum of all 32-bit words before it
 * (W AudCmdAppendChecksum 0x11c80 / AudCmdSum32 0x11c40; words as the SH4 reads them, LE).
 * W leaves the pad and the bytes after the checksum as whatever its stack held; here zero. */
static void cmd_frame(uint8_t out[CMD_SIZE], unsigned id, const uint8_t *payload, unsigned len)
{
    unsigned padded = (len + 3u) & ~3u, i;
    uint32_t sum = 0;
    memset(out, 0, CMD_SIZE);
    out[0] = 0;
    out[1] = 0;
    put_le16(out + 2, 0xFFFF);
    out[4] = FBLOCK_AUDIODEC;
    out[5] = DEC_INDEX;
    put_le16(out + 6, id);
    out[8] = OP_REQUEST;
    out[9] = 0;
    put_le16(out + 10, len);
    if (len)
        memcpy(out + CMD_HDR, payload, len);
    for (i = 0; i < CMD_HDR + padded; i += 4)
        sum += get_le32(out + i);
    put_le32(out + CMD_HDR + padded, sum);
}

/* Every command but START. Refuses ids outside k_allowed_cmds, and START itself (start_build
 * is its only builder). out is zeroed on refusal. */
static int cmd_build(uint8_t out[CMD_SIZE], unsigned id, const uint8_t *payload, unsigned len)
{
    memset(out, 0, CMD_SIZE);
    if (id == CMD_START) {
        LOGE(TAG, "[%s] START must come from start_build: not built", dra300_pcm_strerror(DRA300_E_REFUSED));
        return DRA300_E_REFUSED;
    }
    if (!cmd_allowed(id) || len > CMD_PAYLOAD_MAX) {
        LOGE(TAG, "[%s] command 0x%02x (%u payload bytes) is not one this module sends: not built",
             dra300_pcm_strerror(DRA300_E_REFUSED), id, len);
        return DRA300_E_REFUSED;
    }
    cmd_frame(out, id, payload, len);
    return DRA300_OK;
}

/* The one builder of a WAVE session's START: always {1, 0x50 WAVE, 0} (W AudPrepareStartCmd, media type 0x2000),
 * and only for a format the firmware's WAVE decoder accepts. */
static int start_build(uint8_t out[CMD_SIZE], int rate, int channels, int bits)
{
    static const uint8_t payload[3] = {1, CODEC_WAVE, 0};
    memset(out, 0, CMD_SIZE);
    if (!dra300_pcm_format_ok(rate, channels, bits)) {
        LOGE(TAG, "[%s] START refused: %d Hz %d ch %d bit is not a WAVE format the DSP accepts",
             dra300_pcm_strerror(DRA300_E_FORMAT), rate, channels, bits);
        return DRA300_E_FORMAT;
    }
    cmd_frame(out, CMD_START, payload, sizeof(payload));
    return DRA300_OK;
}

/* The one builder of an AAC session's START: always {1, 0x13 M4A, 0} (W AudPrepareStartCmd, media type 0x800). */
static int start_build_aac(uint8_t out[CMD_SIZE], int rate, int channels)
{
    static const uint8_t payload[3] = {1, CODEC_M4A, 0};
    memset(out, 0, CMD_SIZE);
    if (!dra300_aac_format_ok(rate, channels)) {
        LOGE(TAG, "[%s] START refused: AAC-LC %d Hz %d ch is not a format this module sends",
             dra300_pcm_strerror(DRA300_E_FORMAT), rate, channels);
        return DRA300_E_FORMAT;
    }
    cmd_frame(out, CMD_START, payload, sizeof(payload));
    return DRA300_OK;
}

/* Checked on every message right before it goes to the command channel. */
static int cmd_check(const struct dra300_pcm *p, const uint8_t *m)
{
    unsigned id = get_le16(m + 6), len = get_le16(m + 10), padded = (len + 3u) & ~3u, i;
    uint32_t sum = 0;
    const char *why = NULL;
    if (m[0] || m[1] || get_le16(m + 2) != 0xFFFF || m[4] != FBLOCK_AUDIODEC || m[5] != DEC_INDEX ||
        m[8] != OP_REQUEST || m[9])
        why = "header is not an AudioDecoder request for decoder 3";
    else if (!cmd_allowed(id))
        why = "command id not in the allowed set";
    else if (len > CMD_PAYLOAD_MAX)
        why = "payload too long";
    else if (id == CMD_START && p->aac &&
             (len != 3 || m[CMD_HDR] != 1 || m[CMD_HDR + 1] != CODEC_M4A || m[CMD_HDR + 2] != 0))
        why = "START is not codec 0x13 (AAC-LC units) in an AAC session";
    else if (id == CMD_START && p->aac && !dra300_aac_format_ok(p->rate, p->channels))
        why = "START for an AAC format this module does not send";
    else if (id == CMD_START && !p->aac &&
             (len != 3 || m[CMD_HDR] != 1 || m[CMD_HDR + 1] != CODEC_WAVE || m[CMD_HDR + 2] != 0))
        why = "START is not codec 0x50 (WAVE)";
    else if (id == CMD_START && !p->aac && !dra300_pcm_format_ok(p->rate, p->channels, p->bits))
        why = "START for a format the WAVE decoder refuses";
    if (!why) {
        for (i = 0; i < CMD_HDR + padded; i += 4)
            sum += get_le32(m + i);
        if (sum != get_le32(m + CMD_HDR + padded))
            why = "checksum does not match";
    }
    if (why) {
        LOGE(TAG, "[%s] not sent: %s (id 0x%02x, len %u, payload %02x %02x %02x)",
             dra300_pcm_strerror(DRA300_E_REFUSED), why, id, len, m[CMD_HDR], m[CMD_HDR + 1], m[CMD_HDR + 2]);
        return DRA300_E_REFUSED;
    }
    return DRA300_OK;
}

/* 32-byte pseudo pack (W FillPseudoPack 0x12a00, the WAVE branch). pos_ms = bytes since
 * start * 8000 / bitrate, the form W writes when the graph knows the bitrate. */
static int pack_build(uint8_t h[PACK_HDR], int rate, int channels, int bits, uint32_t len, int first,
                      uint32_t pos_ms)
{
    memset(h, 0, PACK_HDR);
    if (!dra300_pcm_format_ok(rate, channels, bits)) {
        LOGE(TAG, "[%s] pack refused: %d Hz %d ch %d bit", dra300_pcm_strerror(DRA300_E_FORMAT), rate,
             channels, bits);
        return DRA300_E_FORMAT;
    }
    h[0] = 0x00;                          /* sSTART_CODE W 0x1e0c8: 00 00 01 BA 80 00 */
    h[1] = 0x00;
    h[2] = 0x01;
    h[3] = 0xBA;
    h[4] = 0x80;
    h[5] = 0x00;
    put_be32(h + 6, len);
    h[0xA] = 0x01;
    h[0xB] = 0x89;
    h[0xC] = 0xC3;
    h[0xD] = 0xF8;
    h[0xE] = PACK_TYPE_WAVE;
    h[0xF] = first ? 1 : 0;
    h[0x10] = 0x00;
    h[0x11] = 0x01;
    h[0x12] = (uint8_t)channels;
    h[0x13] = (uint8_t)bits;              /* W GetWAVBitsPerSampleIndex: the bit count itself */
    put_be32(h + 0x14, (uint32_t)rate);
    put_be32(h + 0x18, pos_ms);
    return DRA300_OK;
}

/* The same for one AAC-LC access unit (W FillPseudoPack, the 0x800 branch): only the sample-rate index follows the
 * stream type, the rest of the codec bytes stay 0. */
static int pack_build_aac(uint8_t h[PACK_HDR], int rate, uint32_t len, int first, uint32_t pos_ms)
{
    const int idx = aac_rate_index(rate);
    memset(h, 0, PACK_HDR);
    if (idx < 0 || !len || len > DRA300_AAC_UNIT_MAX) {
        LOGE(TAG, "[%s] pack refused: AAC unit of %u bytes at %d Hz", dra300_pcm_strerror(DRA300_E_FORMAT),
             (unsigned)len, rate);
        return DRA300_E_FORMAT;
    }
    h[2] = 0x01;
    h[3] = 0xBA;
    h[4] = 0x80;
    put_be32(h + 6, len);
    h[0xA] = 0x01;
    h[0xB] = 0x89;
    h[0xC] = 0xC3;
    h[0xD] = 0xF8;
    h[0xE] = PACK_TYPE_M4A;
    h[0xF] = first ? 1 : 0;
    h[0x10] = (uint8_t)idx;
    put_be32(h + 0x18, pos_ms);
    return DRA300_OK;
}

/* ---------------- DSP -> host (libdspipc threads) ---------------- */

/* With p->lock held. A full queue drops the message and counts it (logged as lost). */
static void q_put(struct dra300_pcm *p, const uint8_t *m, unsigned size, int stream)
{
    struct dsp_msg *e;
    if (p->q_w - p->q_r >= MSGQ_LEN) {
        p->st.msgs_lost++;
        return;
    }
    e = &p->q[p->q_w % MSGQ_LEN];
    e->size = size;
    e->stream = stream;
    memcpy(e->b, m, size > MSG_MAX ? MSG_MAX : size);
    p->q_w++;
}

static int on_cmd_msg(void *ch, unsigned size, const uint8_t *m, void *user)
{
    struct dra300_pcm *p = user;
    unsigned id;
    (void)ch;
    if (!p || !m)
        return 0;
    pthread_mutex_lock(&p->lock);
    q_put(p, m, size, 0);
    if (size >= 9) {
        id = get_le16(m + 6);
        if (m[8] == OP_ERROR)
            p->st.error_replies++;
        if (id == CMD_TIMEINFO && m[8] != OP_ERROR && size >= 0x20) {
            /* W dspipc_CmdMsgCB case 0xA7: BE32 +0xC decoded, +0x10 elapsed, +0x14 level, +0x1C consumed */
            p->st.dsp_decoded = get_be32(m + 0x0C);
            p->st.dsp_elapsed = get_be32(m + 0x10);
            p->st.dsp_level = get_be32(m + 0x14);
            p->st.dsp_consumed = get_be32(m + 0x1C);
            p->st.timeinfo_replies++;
        } else if (id == MSG_AUDIO_OUT && size >= 0x0D) {
            p->st.audio_out = m[0x0C] ? 1 : 0;
        }
        /* A reply ends the wait of the command with the same id. */
        if (p->wait_id && id == p->wait_id && !p->wait_done) {
            p->wait_done = 1;
            p->reply_op = m[8];
            p->reply_code = size > 0x0C ? m[0x0C] : 0;
            p->reply_info = size > 0x0D ? m[0x0D] : 0;
        }
    }
    if (p->waiters > 0)
        pthread_cond_broadcast(&p->cond);
    pthread_mutex_unlock(&p->lock);
    return 0;
}

static int on_stream_msg(void *ch, unsigned size, const uint8_t *m, void *user)
{
    struct dra300_pcm *p = user;
    (void)ch;
    if (!p || !m)
        return 0;
    pthread_mutex_lock(&p->lock);
    p->stream_msgs++;
    q_put(p, m, size, 1);
    pthread_mutex_unlock(&p->lock);
    return 0;
}

/* W dspipc_StreamBufferReturnedCB 0x13ac0: the buffer is known by the memory id of the list's
 * first range. */
static int on_buffer_back(void *ch, const struct dra300_sg *sg, void *user)
{
    struct dra300_pcm *p = user;
    int i, found = 0;
    (void)ch;
    if (!p || !sg)
        return 0;
    pthread_mutex_lock(&p->lock);
    for (i = 0; i < 2; i++) {
        if (p->have_mem[i] && sg->e[0].mem_id == p->mem[i].id && p->busy[i]) {
            p->busy[i] = 0;
            p->st.buffers_returned++;
            found = 1;
            break;
        }
    }
    if (!found)
        p->unknown_returns++;
    if (p->waiters > 0)
        pthread_cond_broadcast(&p->cond);
    pthread_mutex_unlock(&p->lock);
    return 0;
}

/* Logs what the callbacks queued (caller's thread, lock not held while logging). */
static void log_dsp_msgs(struct dra300_pcm *p)
{
    struct dsp_msg m;
    unsigned long lost = 0;
    for (;;) {
        pthread_mutex_lock(&p->lock);
        if (p->q_r == p->q_w) {
            lost = p->st.msgs_lost - p->lost_logged;
            p->lost_logged = p->st.msgs_lost;
            pthread_mutex_unlock(&p->lock);
            break;
        }
        m = p->q[p->q_r % MSGQ_LEN];
        p->q_r++;
        pthread_mutex_unlock(&p->lock);
        if (m.stream) {
            cp_log_hex(CP_LOG_INFO, TAG, "DSP stream-channel message", m.b, m.size > MSG_MAX ? MSG_MAX : m.size,
                       MSG_MAX);
        } else if (m.size < 9) {
            cp_log_hex(CP_LOG_WARN, TAG, "DSP message too short", m.b, m.size, MSG_MAX);
        } else {
            unsigned id = get_le16(m.b + 6), op = m.b[8];
            enum cp_log_level hex_lvl =
                op == OP_ERROR ? CP_LOG_WARN : (id == CMD_TIMEINFO ? CP_LOG_TRACE : CP_LOG_DEBUG);
            if (op == OP_ERROR)
                LOGW(TAG, "[%s] DSP error reply to %s (0x%02x): code 0x%02x info 0x%02x",
                     dra300_pcm_strerror(DRA300_E_DSP), cmd_name(id), id, m.size > 0x0C ? m.b[0x0C] : 0,
                     m.size > 0x0D ? m.b[0x0D] : 0);
            else if (id == MSG_AUDIO_OUT && m.size >= 0x0D)
                LOGI(TAG, "DSP audio output %s (0xB0)", m.b[0x0C] ? "on" : "off");
            else if (id == CMD_TIMEINFO && m.size >= 0x20)
                LOGD(TAG, "DSP time info: decoded %u, elapsed %u, buffer level %u, consumed %u bytes",
                     (unsigned)get_be32(m.b + 0x0C), (unsigned)get_be32(m.b + 0x10),
                     (unsigned)get_be32(m.b + 0x14), (unsigned)get_be32(m.b + 0x1C));
            else if (!cmd_allowed(id) && id != MSG_AUDIO_OUT)
                LOGI(TAG, "DSP message 0x%02x not expected on decoder 3's channel", id);
            if (CP_LOG_ON(hex_lvl)) {
                char label[96];
                snprintf(label, sizeof(label), "DSP %s 0x%02x op 0x%02x", cmd_name(id), id, op);
                cp_log_hex(hex_lvl, TAG, label, m.b, m.size > MSG_MAX ? MSG_MAX : m.size, MSG_MAX);
            }
        }
    }
    if (lost)
        LOGW(TAG, "%lu DSP messages arrived while the log queue was full and were not logged", lost);
}

/* ---------------- host -> DSP ---------------- */

/* The single path to the command channel: cmd_check, then dspipc_sendmessage(ch, 0x70, buf)
 * as W does. wait_ms > 0 waits for the reply with the same id. */
static int cmd_send(struct dra300_pcm *p, uint8_t buf[CMD_SIZE], int wait_ms)
{
    unsigned id = get_le16(buf + 6);
    struct timespec dl;
    int rc, r = DRA300_OK;
    if (cmd_check(p, buf) != DRA300_OK) {
        pthread_mutex_lock(&p->lock);
        p->st.refused++;
        pthread_mutex_unlock(&p->lock);
        return DRA300_E_REFUSED;
    }
    pthread_mutex_lock(&p->lock);
    p->wait_id = wait_ms > 0 ? id : 0;
    p->wait_done = 0;
    p->reply_op = 0;
    pthread_mutex_unlock(&p->lock);
    rc = p->ipc->sendmessage(p->cmd, CMD_SIZE, buf);
    if (rc != 0) {
        LOGE(TAG, "[%s] dspipc_sendmessage %s: %d", dra300_pcm_strerror(DRA300_E_IPC), cmd_name(id), rc);
        pthread_mutex_lock(&p->lock);
        p->wait_id = 0;
        pthread_mutex_unlock(&p->lock);
        return DRA300_E_IPC;
    }
    cp_log(id == CMD_TIMEINFO ? CP_LOG_TRACE : CP_LOG_DEBUG, TAG, "sent %s (0x%02x)", cmd_name(id), id);
    if (wait_ms <= 0)
        return DRA300_OK;
    pthread_mutex_lock(&p->lock);
    if (!p->wait_done) {
        deadline_in(&dl, wait_ms);
        p->waiters++;
        while (!p->wait_done)
            if (pthread_cond_timedwait(&p->cond, &p->lock, &dl) == ETIMEDOUT)
                break;
        p->waiters--;
    }
    if (!p->wait_done)
        r = DRA300_E_TIMEOUT;
    else if (p->reply_op == OP_ERROR)
        r = DRA300_E_DSP;
    p->wait_id = 0;
    pthread_mutex_unlock(&p->lock);
    if (r == DRA300_E_TIMEOUT)
        LOGW(TAG, "[%s] no reply to %s (0x%02x) in %d ms", dra300_pcm_strerror(r), cmd_name(id), id, wait_ms);
    return r;
}

/* Builds and sends one command (not START). Push mode skips PAUSE, RESUME and FLUSH as
 * W mmipc_sendcommand does (user+0x21c != 0). */
static int cmd_do(struct dra300_pcm *p, unsigned id, const uint8_t *payload, unsigned len, int wait_ms)
{
    uint8_t buf[CMD_SIZE];
    int r;
    if (p->push && (id == CMD_PAUSE || id == CMD_RESUME || id == CMD_FLUSH)) {
        LOGD(TAG, "%s not sent: push mode (mmipc_writer skips it too)", cmd_name(id));
        return DRA300_NOT_SENT;
    }
    r = cmd_build(buf, id, payload, len);
    if (r != DRA300_OK) {
        pthread_mutex_lock(&p->lock);
        p->st.refused++;
        pthread_mutex_unlock(&p->lock);
        return r;
    }
    return cmd_send(p, buf, wait_ms);
}

static int start_do(struct dra300_pcm *p, int wait_ms)
{
    uint8_t buf[CMD_SIZE];
    int r = p->aac ? start_build_aac(buf, p->rate, p->channels) : start_build(buf, p->rate, p->channels, p->bits);
    if (r != DRA300_OK) {
        pthread_mutex_lock(&p->lock);
        p->st.refused++;
        pthread_mutex_unlock(&p->lock);
        return r;
    }
    return cmd_send(p, buf, wait_ms);
}

/* Hands buffer i's list to the DSP (W mmipc_SendBufferToDsp 0x147e0) and moves on to the
 * other buffer. Lock not held. */
static int submit(struct dra300_pcm *p, int i)
{
    int rc;
    if (!p->sg[i].count)
        return DRA300_OK;
    pthread_mutex_lock(&p->lock);
    p->busy[i] = 1;                    /* before senddata: the return can come at once */
    pthread_mutex_unlock(&p->lock);
    rc = p->ipc->senddata(p->strm, &p->sg[i]);
    if (rc != 0) {
        pthread_mutex_lock(&p->lock);
        p->busy[i] = 0;
        p->broken = 1;
        pthread_mutex_unlock(&p->lock);
        LOGE(TAG, "[%s] dspipc_senddata (%u ranges, %u bytes): %d; session unusable",
             dra300_pcm_strerror(DRA300_E_IPC), (unsigned)p->sg[i].count, (unsigned)p->fill[i], rc);
        return DRA300_E_IPC;
    }
    pthread_mutex_lock(&p->lock);
    p->st.buffers_sent++;
    p->busy_bytes[i] = p->fill[i];
    p->stream_bytes += p->fill[i];
    pthread_mutex_unlock(&p->lock);
    memset(&p->sg[i], 0, sizeof(p->sg[i]));
    p->fill[i] = 0;
    p->packs[i] = 0;
    p->cur = 1 - i;
    return DRA300_OK;
}

/* Waits until buffer i is back from the DSP or the deadline passes (NULL: no wait). */
static int wait_free(struct dra300_pcm *p, int i, const struct timespec *dl)
{
    int free_now;
    pthread_mutex_lock(&p->lock);
    if (p->busy[i] && dl) {
        p->waiters++;
        while (p->busy[i])
            if (pthread_cond_timedwait(&p->cond, &p->lock, dl) == ETIMEDOUT)
                break;
        p->waiters--;
    }
    free_now = !p->busy[i];
    pthread_mutex_unlock(&p->lock);
    return free_now;
}

/* Same as wait_free, computing dl lazily only when buffer i is actually busy. */
static int wait_free_lazy(struct dra300_pcm *p, int i, int timeout_ms, struct timespec *dl, int *dl_set)
{
    int free_now;
    pthread_mutex_lock(&p->lock);
    if (p->busy[i] && timeout_ms > 0) {
        if (!*dl_set) {
            deadline_in(dl, timeout_ms);
            *dl_set = 1;
        }
        p->waiters++;
        while (p->busy[i])
            if (pthread_cond_timedwait(&p->cond, &p->lock, dl) == ETIMEDOUT)
                break;
        p->waiters--;
    }
    free_now = !p->busy[i];
    pthread_mutex_unlock(&p->lock);
    return free_now;
}

static int wait_all_back(struct dra300_pcm *p, int ms)
{
    struct timespec dl;
    deadline_in(&dl, ms);
    return wait_free(p, 0, &dl) && wait_free(p, 1, &dl);
}

/* ---------------- API ---------------- */

void dra300_pcm_cfg_default(struct dra300_pcm_cfg *cfg)
{
    if (!cfg)
        return;
    cfg->rate = 48000;
    cfg->channels = 2;
    cfg->bits = 16;
    cfg->push = 1;
    cfg->reply_ms = 1000;
    cfg->pull_packs = SG_ENTRIES_MAX;
    cfg->aac = 0;
}

/* Closes what is open; p is freed unless a channel did not close (its thread could still call
 * back into p: then p is kept, and that is logged). */
static void teardown(struct dra300_pcm *p)
{
    int i, rc, keep = 0;
    if (p->cmd) {
        rc = p->ipc->close(p->cmd);
        if (rc) {
            LOGE(TAG, "[%s] dspipc_closechannel command 0x%02x: %d", dra300_pcm_strerror(DRA300_E_IPC),
                 CMD_CHANNEL, rc);
            keep = 1;
        }
        p->cmd = NULL;
    }
    if (p->strm) {
        rc = p->ipc->close(p->strm);
        if (rc) {
            LOGE(TAG, "[%s] dspipc_closechannel stream 0x%02x: %d", dra300_pcm_strerror(DRA300_E_IPC),
                 STREAM_CHANNEL, rc);
            keep = 1;
        }
        p->strm = NULL;
    }
    for (i = 0; i < 2; i++) {
        if (!p->have_mem[i])
            continue;
        rc = p->ipc->free(p->h, &p->mem[i]);
        if (rc)
            LOGE(TAG, "[%s] dspipc_free buffer %d: %d", dra300_pcm_strerror(DRA300_E_IPC), i, rc);
        p->have_mem[i] = 0;
    }
    if (p->h) {
        rc = p->ipc->destroy(p->h);
        if (rc)
            LOGE(TAG, "[%s] dspipc_destroy: %d", dra300_pcm_strerror(DRA300_E_IPC), rc);
        p->h = NULL;
    }
    if (keep) {
        LOGE(TAG, "a channel did not close: its reader thread may still call back, the handle is not freed");
        return;
    }
    pthread_cond_destroy(&p->cond);
    pthread_mutex_destroy(&p->lock);
    free(p);
}

struct dra300_pcm *dra300_pcm_open(const struct dra300_pcm_cfg *cfg)
{
    struct dra300_pcm *p;
    const struct dra300_ipc *ipc = g_ipc;
    uint8_t mode;
    int i, rc;
    if (!cfg) {
        LOGE(TAG, "[%s] open without a config", dra300_pcm_strerror(DRA300_E_ARG));
        return NULL;
    }
    if (cfg->aac && (!dra300_aac_format_ok(cfg->rate, cfg->channels) || cfg->push)) {
        LOGE(TAG, "[%s] AAC-LC %d Hz %d ch, %s mode refused: units go out at 44100 or 48000 Hz, 2 ch, in pull mode; "
                  "nothing opened",
             dra300_pcm_strerror(DRA300_E_FORMAT), cfg->rate, cfg->channels, cfg->push ? "push" : "pull");
        return NULL;
    }
    if (!cfg->aac && !dra300_pcm_format_ok(cfg->rate, cfg->channels, cfg->bits)) {
        LOGE(TAG, "[%s] %d Hz %d ch %d bit refused: the DSP's WAVE decoder takes 1..2 ch, 8/16/24/32 bit, "
                  "8000..48000 Hz (9 rates); nothing opened",
             dra300_pcm_strerror(DRA300_E_FORMAT), cfg->rate, cfg->channels, cfg->bits);
        return NULL;
    }
    if ((cfg->push != 0 && cfg->push != 1) || cfg->reply_ms <= 0 || cfg->pull_packs < 1 || cfg->pull_packs > 64) {
        LOGE(TAG, "[%s] push %d / reply_ms %d / pull_packs %d refused", dra300_pcm_strerror(DRA300_E_ARG), cfg->push,
             cfg->reply_ms, cfg->pull_packs);
        return NULL;
    }
    if (ipc->load() != 0)
        return NULL;
    p = calloc(1, sizeof(*p));
    if (!p) {
        LOGE(TAG, "[%s] open", dra300_pcm_strerror(DRA300_E_NOMEM));
        return NULL;
    }
    p->ipc = ipc;
    pthread_mutex_init(&p->lock, NULL);
    pthread_cond_init(&p->cond, NULL);
    p->rate = cfg->rate;
    p->channels = cfg->channels;
    p->bits = cfg->bits;
    p->frame_bytes = cfg->channels * cfg->bits / 8;
    p->aac = cfg->aac != 0;
    p->push = cfg->push;
    p->reply_ms = cfg->reply_ms;
    p->buf_size = cfg->push ? BUF_PUSH : BUF_PULL;
    p->max_packs = cfg->push ? SG_ENTRIES_MAX : cfg->pull_packs;   /* push: one 2 KB pack fills a buffer anyway */
    p->first_pack = 1;
    p->st.audio_out = -1;
    p->st.dsp_level = DRA300_LEVEL_UNSET;

    rc = ipc->create(DRA300_DEV, &p->h);
    if (rc != 0) {
        LOGE(TAG, "[%s] dspipc_create %s: %d", dra300_pcm_strerror(DRA300_E_IPC), DRA300_DEV, rc);
        p->h = NULL;
        goto fail;
    }
    for (i = 0; i < 2; i++) {
        rc = ipc->alloc(p->h, p->buf_size, &p->mem[i]);
        if (rc != 0 || !p->mem[i].ptr) {
            LOGE(TAG, "[%s] dspipc_alloc %u bytes (buffer %d): %d", dra300_pcm_strerror(DRA300_E_IPC),
                 p->buf_size, i, rc);
            goto fail;
        }
        p->have_mem[i] = 1;
        memset(p->mem[i].ptr, 0xFF, p->buf_size);   /* as W */
    }
    rc = ipc->open_command(p->h, CMD_CHANNEL, on_cmd_msg, p, &p->cmd, CHANNEL_PRIO);
    if (rc != 0) {
        LOGE(TAG, "[%s] dspipc_opencommandchannel_prio 0x%02x: %d", dra300_pcm_strerror(DRA300_E_IPC),
             CMD_CHANNEL, rc);
        p->cmd = NULL;
        goto fail;
    }
    rc = ipc->open_stream(p->h, STREAM_CHANNEL, on_stream_msg, on_buffer_back, p, &p->strm, CHANNEL_PRIO);
    if (rc != 0) {
        LOGE(TAG, "[%s] dspipc_openstreamchannel_prio 0x%02x: %d", dra300_pcm_strerror(DRA300_E_IPC),
             STREAM_CHANNEL, rc);
        p->strm = NULL;
        goto fail;
    }
    if (p->aac)
        LOGI(TAG, "decoder 3 open (%s, command 0x%02x, stream 0x%02x, 2 x %u bytes): AAC-LC units %d Hz %d ch, pull "
                  "mode, a buffer at %d units",
             ipc->name, CMD_CHANNEL, STREAM_CHANNEL, p->buf_size, p->rate, p->channels, p->max_packs);
    else
        LOGI(TAG, "decoder 3 open (%s, command 0x%02x, stream 0x%02x, 2 x %u bytes): %d Hz %d ch %d bit, %s mode, "
                  "a buffer at %d packs",
             ipc->name, CMD_CHANNEL, STREAM_CHANNEL, p->buf_size, p->rate, p->channels, p->bits,
             p->push ? "push" : "pull", p->push ? 1 : p->max_packs);

    /* W mmipc_Resume 0x16640: RESET_CONSUMED_BYTES (result unused), STOP, PUSH_OR_PULL and
     * START must be answered, FLUSH only when pending, RESUME (result unused). */
    rc = cmd_do(p, CMD_RESETBYTES, NULL, 0, p->reply_ms);
    if (rc < 0)
        LOGW(TAG, "[%s] RESET_CONSUMED_BYTES: going on (mmipc_writer ignores it too)", dra300_pcm_strerror(rc));
    rc = cmd_do(p, CMD_STOP, NULL, 0, p->reply_ms);
    if (rc == DRA300_E_DSP) {
        LOGW(TAG, "STOP answered with an error (decoder idle?): going on, as mmipc_writer does");
    } else if (rc < 0) {
        LOGE(TAG, "[%s] STOP failed: decoder 3 not started", dra300_pcm_strerror(rc));
        goto fail;
    }
    mode = (uint8_t)p->push;
    rc = cmd_do(p, CMD_PUSHPULL, &mode, 1, p->reply_ms);
    if (rc < 0) {
        LOGE(TAG, "[%s] PUSH_OR_PULL %d failed: decoder 3 not started", dra300_pcm_strerror(rc), p->push);
        goto fail;
    }
    rc = start_do(p, p->reply_ms);
    if (rc < 0) {
        if (p->aac)
            LOGE(TAG, "[%s] START (AAC-LC units %d Hz %d ch) failed", dra300_pcm_strerror(rc), p->rate, p->channels);
        else
            LOGE(TAG, "[%s] START (WAVE %d Hz %d ch %d bit) failed", dra300_pcm_strerror(rc), p->rate, p->channels,
                 p->bits);
        goto fail;
    }
    rc = cmd_do(p, CMD_RESUME, NULL, 0, p->reply_ms);
    if (rc < 0)
        LOGW(TAG, "[%s] RESUME: going on (mmipc_writer ignores it too)", dra300_pcm_strerror(rc));
    log_dsp_msgs(p);
    if (p->aac)
        LOGI(TAG, "decoder 3 started: AAC-LC units (0x13) %d Hz %d ch", p->rate, p->channels);
    else
        LOGI(TAG, "decoder 3 started: WAVE (0x50) %d Hz %d ch %d bit", p->rate, p->channels, p->bits);
    return p;
fail:
    log_dsp_msgs(p);
    teardown(p);
    return NULL;
}

/* Counts the pack just put at p->fill[i] (size bytes with its header and padding) into buffer i's list. */
static void list_pack(struct dra300_pcm *p, int i, uint32_t size)
{
    if (p->sg[i].count < SG_ENTRIES_MAX) {
        p->sg[i].e[p->sg[i].count].size = size;
        p->sg[i].e[p->sg[i].count].offset = p->fill[i];
        p->sg[i].e[p->sg[i].count].mem_id = p->mem[i].id;
        p->sg[i].count++;
    } else {
        p->sg[i].e[p->sg[i].count - 1].size += size;   /* right after it in the buffer */
    }
    p->packs[i]++;
    p->fill[i] += size;
    p->first_pack = 0;
    p->st.packs++;
}

/* Zero bytes at the end of buffer i up to the end of the DSP's range, as the last list entry's continuation (or an entry
 * of their own). Returns how many. */
static uint32_t pad_to_range(struct dra300_pcm *p, int i)
{
    const uint32_t at = (uint32_t)((p->stream_bytes + p->fill[i]) % DRA300_RANGE);
    uint32_t n = at ? DRA300_RANGE - at : 0u;
    if (n > p->buf_size - p->fill[i])
        n = 0;                       /* cannot happen with pull buffers (32 KB) */
    if (!n)
        return 0;
    memset((uint8_t *)p->mem[i].ptr + p->fill[i], 0, n);
    if (p->sg[i].count && p->sg[i].count >= SG_ENTRIES_MAX) {
        p->sg[i].e[p->sg[i].count - 1].size += n;
    } else {
        p->sg[i].e[p->sg[i].count].size = n;
        p->sg[i].e[p->sg[i].count].offset = p->fill[i];
        p->sg[i].e[p->sg[i].count].mem_id = p->mem[i].id;
        p->sg[i].count++;
    }
    p->fill[i] += n;
    p->st.pad_bytes += n;
    return n;
}

int dra300_pcm_write_unit(struct dra300_pcm *p, const uint8_t *au, size_t len, int timeout_ms, int pad,
                          uint32_t *pad_bytes)
{
    const uint32_t padded = ((uint32_t)len + 3u) & ~3u;
    struct timespec dl;
    int dl_set = 0, submitted = 0;
    uint8_t *dst;
    int i, r;
    if (pad_bytes)
        *pad_bytes = 0;
    if (!p || !p->aac || !au || !len || len > DRA300_AAC_UNIT_MAX || timeout_ms < 0)
        return DRA300_E_ARG;
    if (p->broken)
        return DRA300_E_BROKEN;
    for (;;) {
        i = p->cur;
        if (!wait_free_lazy(p, i, timeout_ms, &dl, &dl_set)) {
            log_dsp_msgs(p);
            return DRA300_E_TIMEOUT;
        }
        if (p->buf_size - p->fill[i] >= PACK_HDR + padded)
            break;
        r = submit(p, i);   /* no room for it: what is in the buffer goes now */
        submitted = 1;
        if (r < 0)
            return r;
    }
    dst = (uint8_t *)p->mem[i].ptr + p->fill[i];
    r = pack_build_aac(dst, p->rate, (uint32_t)len, p->first_pack,
                       (uint32_t)(p->disc_units * AAC_UNIT_SAMPLES * 1000u / (uint64_t)p->rate));
    if (r != DRA300_OK)
        return r;
    memcpy(dst + PACK_HDR, au, len);
    memset(dst + PACK_HDR + len, 0, padded - len);
    list_pack(p, i, PACK_HDR + padded);
    p->disc_units++;
    p->st.bytes_written += len;
    r = DRA300_OK;
    if (p->packs[i] >= p->max_packs) {
        /* a buffer of a range or more completes the range it starts in; a shorter one may not, so it ends its own */
        const uint32_t n = pad || p->fill[i] < DRA300_RANGE ? pad_to_range(p, i) : 0u;
        if (pad_bytes)
            *pad_bytes = n;
        r = submit(p, i);
        submitted = 1;
    }
    if (submitted || r < 0)
        log_dsp_msgs(p);
    return r < 0 ? r : 1;
}

long dra300_pcm_write(struct dra300_pcm *p, const void *pcm, size_t frames, int timeout_ms)
{
    const uint8_t *src = pcm;
    size_t done = 0;
    struct timespec dl;
    int dl_set = 0, timed_out = 0;
    if (!p || p->aac || (!pcm && frames) || timeout_ms < 0)
        return DRA300_E_ARG;
    if (p->broken)
        return DRA300_E_BROKEN;
    while (done < frames) {
        int i = p->cur, r;
        uint32_t space, n, len, padded, max_n, pos_ms;
        uint8_t *dst;
        if (!wait_free_lazy(p, i, timeout_ms, &dl, &dl_set)) {
            timed_out = 1;
            break;
        }
        space = p->buf_size - p->fill[i];
        if (p->packs[i] >= p->max_packs || space < PACK_HDR + (uint32_t)p->frame_bytes + 3u) {
            r = submit(p, i);
            if (r < 0)
                return r;   /* the buffer's frames are lost: the session is broken */
            continue;
        }
        max_n = (space - PACK_HDR) / (uint32_t)p->frame_bytes;
        n = frames - done < max_n ? (uint32_t)(frames - done) : max_n;
        while (n && PACK_HDR + ((n * (uint32_t)p->frame_bytes + 3u) & ~3u) > space)
            n--;
        len = n * (uint32_t)p->frame_bytes;
        padded = (len + 3u) & ~3u;
        dst = (uint8_t *)p->mem[i].ptr + p->fill[i];
        pos_ms = (uint32_t)(p->disc_bytes * 8000u / ((uint64_t)p->rate * (uint64_t)p->channels * (uint64_t)p->bits));
        if (pack_build(dst, p->rate, p->channels, p->bits, len, p->first_pack, pos_ms) != DRA300_OK) {
            p->broken = 1;
            return DRA300_E_FORMAT;
        }
        memcpy(dst + PACK_HDR, src + done * (size_t)p->frame_bytes, len);
        memset(dst + PACK_HDR + len, 0, padded - len);
        list_pack(p, i, PACK_HDR + padded);
        p->disc_bytes += len;
        p->st.bytes_written += len;
        done += n;
        if (p->fill[i] == p->buf_size || p->packs[i] >= p->max_packs) {
            r = submit(p, i);
            if (r < 0)
                return r;   /* the buffer's frames are lost: the session is broken */
        }
    }
    log_dsp_msgs(p);
    if (!done && frames && timed_out)
        return DRA300_E_TIMEOUT;
    return (long)done;
}

int dra300_pcm_drain(struct dra300_pcm *p, int timeout_ms)
{
    int r;
    if (!p || timeout_ms < 0)
        return DRA300_E_ARG;
    if (p->broken)
        return DRA300_E_BROKEN;
    r = submit(p, p->cur);
    if (r < 0)
        return r;
    r = wait_all_back(p, timeout_ms) ? DRA300_OK : DRA300_E_TIMEOUT;
    log_dsp_msgs(p);
    return r;
}

/* Drops the unsent part of the buffer being filled; returns the PCM bytes dropped. */
static uint64_t drop_unsent(struct dra300_pcm *p)
{
    int i = p->cur;
    uint32_t k;
    uint64_t bytes = 0;
    for (k = 0; k < p->sg[i].count; k++) {
        /* an entry holds one pack, or (the last one, beyond SG_ENTRIES_MAX packs) several in a row */
        uint32_t off = p->sg[i].e[k].offset, end = off + p->sg[i].e[k].size;
        while (off + PACK_HDR <= end) {
            uint32_t len = get_be32((const uint8_t *)p->mem[i].ptr + off + 6);
            bytes += len;
            off += PACK_HDR + ((len + 3u) & ~3u);
        }
    }
    memset(&p->sg[i], 0, sizeof(p->sg[i]));
    p->fill[i] = 0;
    p->packs[i] = 0;
    p->st.bytes_dropped += bytes;
    return bytes;
}

int dra300_pcm_flush(struct dra300_pcm *p)
{
    uint64_t dropped;
    int r;
    if (!p)
        return DRA300_E_ARG;
    if (p->broken)
        return DRA300_E_BROKEN;
    dropped = drop_unsent(p);
    p->first_pack = 1;
    p->disc_bytes = 0;
    p->disc_units = 0;
    if (p->aac && !p->push && p->stream_bytes % DRA300_RANGE) {
        /* the range being filled goes into its ring before the FLUSH: after it, its packs would be decoded at the
         * start of what comes next */
        struct timespec dl;
        uint32_t n = 0;
        int i = p->cur, back;
        deadline_in(&dl, DRA300_FLUSH_PAD_MS);
        if (wait_free(p, i, &dl)) {
            n = pad_to_range(p, i);
            r = submit(p, i);
            if (r < 0)
                return r;
        }
        back = wait_free(p, 0, &dl) && wait_free(p, 1, &dl);
        if (!n || !back)
            LOGW(TAG, "[%s] flush: the DSP's range not completed (%u zero bytes sent, buffers back %d in %d ms): "
                      "what it holds of it comes after the FLUSH",
                 dra300_pcm_strerror(DRA300_E_TIMEOUT), (unsigned)n, back, DRA300_FLUSH_PAD_MS);
    }
    r = cmd_do(p, CMD_FLUSH, NULL, 0, p->reply_ms);
    LOGI(TAG, "flush: %llu unsent bytes dropped, %s", (unsigned long long)dropped,
         r == DRA300_NOT_SENT ? "FLUSH not sent (push mode)" : r == DRA300_OK ? "FLUSH answered"
                                                                               : dra300_pcm_strerror(r));
    log_dsp_msgs(p);
    return r;
}

int dra300_pcm_pause(struct dra300_pcm *p, int pause)
{
    int r;
    if (!p)
        return DRA300_E_ARG;
    if (p->broken)
        return DRA300_E_BROKEN;
    r = cmd_do(p, pause ? CMD_PAUSE : CMD_RESUME, NULL, 0, p->reply_ms);
    if (r >= 0)
        p->paused = pause != 0;
    LOGI(TAG, "%s: %s", pause ? "pause" : "resume",
         r == DRA300_NOT_SENT ? "not sent (push mode: stop writing instead)" : dra300_pcm_strerror(r));
    log_dsp_msgs(p);
    return r;
}

/* query_ms > 0: REQ_TIMEINFO first, its reply waited for at most query_ms. */
static int stats_do(struct dra300_pcm *p, int query_ms, struct dra300_pcm_stats *st)
{
    int r = DRA300_OK;
    if (!p || !st)
        return DRA300_E_ARG;
    if (query_ms > 0) {
        if (p->broken)
            r = DRA300_E_BROKEN;
        else
            r = cmd_do(p, CMD_TIMEINFO, NULL, 0, query_ms);
    }
    log_dsp_msgs(p);
    pthread_mutex_lock(&p->lock);
    *st = p->st;
    st->buffers_with_dsp = p->busy[0] + p->busy[1];
    st->stream_bytes = p->stream_bytes;
    st->with_dsp_bytes = (p->busy[0] ? p->busy_bytes[0] : 0u) + (p->busy[1] ? p->busy_bytes[1] : 0u);
    pthread_mutex_unlock(&p->lock);
    return r;
}

int dra300_pcm_stats(struct dra300_pcm *p, int query, struct dra300_pcm_stats *st)
{
    return stats_do(p, query && p ? p->reply_ms : 0, st);
}

int dra300_pcm_query(struct dra300_pcm *p, int wait_ms, struct dra300_pcm_stats *st)
{
    if (wait_ms <= 0)
        return DRA300_E_ARG;
    return stats_do(p, wait_ms, st);
}

/* W ReaderTask at end of stream: the rest, then for every type but CDDA a buffer of zeros
 * (no pack header) with list flag 1, then wait for the DSP's buffer level to fall below 101
 * or the audio output to go off. Time info is asked every LEVEL_POLL_MS here (W asks 0xA7
 * from its clock callback while audio is on and wakes on 0xB0 / returned buffers). */
static void play_out(struct dra300_pcm *p, int ms)
{
    struct timespec dl;
    int i, r;
    deadline_in(&dl, ms);
    if (submit(p, p->cur) < 0)
        return;
    i = p->cur;
    if (!wait_free(p, i, &dl)) {
        LOGW(TAG, "[%s] play-out: no free buffer for the end marker in %d ms", dra300_pcm_strerror(DRA300_E_TIMEOUT),
             ms);
        return;
    }
    memset(p->mem[i].ptr, 0, p->buf_size);
    memset(&p->sg[i], 0, sizeof(p->sg[i]));
    p->sg[i].count = 1;
    p->sg[i].flags = SG_FLAG_LAST;
    p->sg[i].e[0].size = p->buf_size;
    p->sg[i].e[0].offset = 0;
    p->sg[i].e[0].mem_id = p->mem[i].id;
    p->fill[i] = p->buf_size;
    if (submit(p, i) < 0)
        return;
    for (;;) {
        uint32_t level;
        int out;
        r = cmd_do(p, CMD_TIMEINFO, NULL, 0, LEVEL_POLL_MS * 4 > p->reply_ms ? p->reply_ms : LEVEL_POLL_MS * 4);
        pthread_mutex_lock(&p->lock);
        level = p->st.dsp_level;
        out = p->st.audio_out;
        pthread_mutex_unlock(&p->lock);
        if (out == 0 || (r == DRA300_OK && level != DRA300_LEVEL_UNSET && level < DRAIN_LEVEL)) {
            LOGI(TAG, "play-out done: buffer level %u, audio output %s", (unsigned)level,
                 out == 0 ? "off" : out == 1 ? "on" : "not reported");
            return;
        }
        if (deadline_passed(&dl)) {
            LOGW(TAG, "[%s] play-out cut after %d ms: buffer level %u, audio output %s",
                 dra300_pcm_strerror(DRA300_E_TIMEOUT), ms, (unsigned)level,
                 out == 1 ? "on" : out == 0 ? "off" : "not reported");
            return;
        }
        sleep_ms(LEVEL_POLL_MS);
    }
}

void dra300_pcm_close(struct dra300_pcm *p, int play_out_ms)
{
    struct dra300_pcm_stats st;
    uint64_t dropped = 0;
    if (!p)
        return;
    if (!p->broken && play_out_ms > 0)
        play_out(p, play_out_ms);
    else
        dropped = drop_unsent(p);
    /* W: on stop, dspipc_drain if a buffer is still out; at the end, wait for both back. */
    if (!wait_all_back(p, p->broken ? 0 : BUFFER_BACK_MS)) {
        int rc = p->ipc->drain(p->strm);
        LOGW(TAG, "buffers still with the DSP at close: dspipc_drain %d", rc);
        if (!wait_all_back(p, BUFFER_BACK_MS))
            LOGE(TAG, "[%s] %d buffer(s) never came back; closing anyway",
                 dra300_pcm_strerror(DRA300_E_TIMEOUT), p->busy[0] + p->busy[1]);
    }
    if (!p->broken) {
        cmd_do(p, CMD_PAUSE, NULL, 0, p->reply_ms);   /* W ReaderTask end: PAUSE, FLUSH (pull only) */
        cmd_do(p, CMD_FLUSH, NULL, 0, p->reply_ms);
    }
    log_dsp_msgs(p);
    pthread_mutex_lock(&p->lock);
    st = p->st;
    pthread_mutex_unlock(&p->lock);
    LOGI(TAG, "decoder 3 closed: %llu bytes in %lu packs (%llu zero bytes to end its ranges), %lu buffers sent / %lu "
              "back, %llu bytes dropped (%llu now), DSP consumed %u, level %u, %lu time infos, %lu error replies, "
              "%lu refused, %lu stream messages, %lu unknown returns, %lu messages not logged",
         (unsigned long long)st.bytes_written, st.packs, (unsigned long long)st.pad_bytes, st.buffers_sent,
         st.buffers_returned,
         (unsigned long long)st.bytes_dropped, (unsigned long long)dropped, (unsigned)st.dsp_consumed,
         (unsigned)st.dsp_level, st.timeinfo_replies, st.error_replies, st.refused, p->stream_msgs,
         p->unknown_returns, st.msgs_lost);
    teardown(p);
}
