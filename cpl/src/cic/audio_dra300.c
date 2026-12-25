/* CarPlay media to the DRA300's decoder 3, CarPlay's only sound path: jitter buffer, drift, underrun,
 * writer thread (audio_dra300.h has the outline). Prompts are not mixed here: they play on FABNavi under
 * connection 0x58 and the CIC mixes them (voice_qnx.c). Only dra300_pcm talks to the DSP; this file never
 * builds a command. */
#include <errno.h>
#include <math.h>
#include <pthread.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#ifdef __QNXNTO__
#include <sched.h>
#endif

#include "cp_log.h"
#include "cpl_paths.h"
#include "dsp_hooks.h"
#include "audio_dra300.h"
#include "dra300_aac.h"

#define TAG "audio-dra300"

#define FIFO_FRAMES 65536u            /* 1.37 s of 48 kHz stereo; a power of two */
#define CEIL_RATE 48015               /* frames/s: never faster than the CIC clock + 312 ppm */
#define CEIL_BURST 4800               /* frames of credit at least (100 ms) */
#define PULL_CEIL_BURST_MUL 4u        /* pull startup credit: 4 bursts + 1 pack (16 packs: 682.5 ms), covers the DSP's ~83 ms ring + its 2 pull buffers + 1 burst headroom */
#define TRIM_SETTLE_US 400000u        /* post-burst/underrun settle window: one clean cut if a burst tail strands the queue */
#define WRITE_WAIT_MS 250             /* one dra300_pcm_write at most */
#define STALL_MS 2000                 /* the DSP took nothing this long: session closed, opened again */
#define STAT_US 5000000u
#define QUERY_MS 40                   /* 0xA7 time info: reply wait (the writer must not stop long) */
#define QUERY_MISSES 3                /* unanswered in a row: not asked again this session */
#define BAND_MS 15                    /* a start or a settled burst this close above the target is not cut */
#define EMA_SHIFT 7                   /* level smoothing: 1/128 per pack, ~1.3 s */
#define RS_TAPS 32                    /* resampler: windowed sinc, this many frames around each output frame */
#define RS_PHASES 128                 /* steps between two frames in its table; linear in between */
#define RS_SPARE 20                   /* frames it needs behind a pack: RS_TAPS / 2 + the pack's own drift, spare */
#define RS_ERR_MS 60                  /* further from the target counts as this far: at most 2000 ppm */
#define RS_SHIFT 8                    /* the error is smoothed again, 1/256 per pack (~2.7 s): the rate moves slowly */
#define RS_BACK_S 30                  /* an error is taken back over this long */
#define OPEN_FAILS 3                  /* failed opens in a row: state FAILED (CPPlugin shows it; there is no other path) */
#define RETRY_MIN_MS 2000
#define RETRY_MAX_MS 30000
#define STOP_PLAY_MS 300              /* dra_out_stop: at most this much of the FIFO is still played */
#define CLOSE_PLAY_OUT_MS 500         /* end of stream wait in dra300_pcm_close */
#define WRITER_PRIO 13                /* cicaalive's main loop runs at 13 (CPL_RTPRIO) */
#define QUIET_PEAK 64                 /* media peaking under this (of 32767, about -54 dBFS) counts as silent */
#define QUIET_LOG_MS 400              /* quiet media this long is logged, and its end: tells a silence in the
                                       * phone's music apart from one the car makes (prompts, connections) */

/* ---------------- time, backend ---------------- */

static uint64_t mono_us(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (uint64_t)t.tv_sec * 1000000u + (uint64_t)t.tv_nsec / 1000u;
}
static uint64_t (*g_dra_now)(void) = mono_us;   /* the host test may set its own */

static void *be_open(const struct dra_out_cfg *cfg)
{
    struct dra300_pcm_cfg pc;
    dra300_pcm_cfg_default(&pc);       /* 48000 Hz, 2 ch, 16 bit: the only format sent */
    pc.push = 0;                       /* pull: what mmipc_writer does for WAVE; the DSP's own clock */
    pc.reply_ms = cfg->reply_ms;
    pc.pull_packs = cfg->pull_packs;
    return dra300_pcm_open(&pc);
}
static long be_write(void *h, const int16_t *pcm, size_t frames, int timeout_ms)
{
    return dra300_pcm_write(h, pcm, frames, timeout_ms);
}
static int be_flush(void *h) { return dra300_pcm_flush(h); }
static int be_query(void *h, int wait_ms, struct dra300_pcm_stats *st) { return dra300_pcm_query(h, wait_ms, st); }
static void be_close(void *h, int play_out_ms) { dra300_pcm_close(h, play_out_ms); }
static void *be_open_aac(const struct dra_out_cfg *cfg, int rate)
{
    struct dra300_pcm_cfg pc;
    dra300_pcm_cfg_default(&pc);
    pc.aac = 1;
    pc.rate = rate;
    pc.push = 0;
    pc.reply_ms = cfg->reply_ms;
    pc.pull_packs = (int)DRA_AAC_BURST;
    return dra300_pcm_open(&pc);
}
static int be_write_unit(void *h, const uint8_t *au, size_t len, int timeout_ms, int pad, uint32_t *pad_bytes)
{
    return dra300_pcm_write_unit(h, au, len, timeout_ms, pad, pad_bytes);
}
static const struct dra_backend k_dra300_be = {"dra300_pcm", be_open, be_write, be_flush, be_query, be_close,
                                               be_open_aac, be_write_unit};
static const struct dra_backend *g_dra_be = &k_dra300_be;   /* the host test may set its fake */

/* What CPPlugin sees (cicplay_audio_state), and decoder 3 being open in this process: g_dra_glock. */
static pthread_mutex_t g_dra_glock = PTHREAD_MUTEX_INITIALIZER;
static int g_dra_state = CPL_AUDIO_OFF;
static int g_dra_handles;

int dra_out_state(void)
{
    int st;
    pthread_mutex_lock(&g_dra_glock);
    st = g_dra_state;
    pthread_mutex_unlock(&g_dra_glock);
    return st;
}

void dra_out_cfg_default(struct dra_out_cfg *c)
{
    if (!c)
        return;
    c->target_ms = CPL_DRA300_MS;
    c->pull_packs = CPL_DRA300_PACKS;
    c->over_ms = 100;
    c->idle_stop_ms = 15000;
    c->reply_ms = 1000;
}

/* ---------------- state ---------------- */

struct dra_out {
    pthread_mutex_t lock;
    pthread_cond_t cond;
    pthread_t tid;
    struct dra_out_cfg cfg;
    const struct dra_backend *be;
    int stop;
    int want_open;                   /* open now (start, new data after an idle stop or a failure) */
    int flush_req;                   /* writer: drop the pending pack, FLUSH (pull) */
    void *h;                         /* writer thread only (and stop, after the join) */

    /* media FIFO, interleaved S16 stereo, indices count frames */
    int16_t *fifo;
    uint32_t f_r, f_w;
    int primed;                      /* 0: silence is written until the FIFO holds the target */
    int reprime_from_underrun;       /* 1: next re-prime arms the post-burst settle check */
    uint64_t trim_settle_at;         /* 0: disarmed; else deadline for one clean post-burst settle cut */
    int32_t ema;                     /* smoothed FIFO level, frames << 8 */
    float *rs;                       /* resampler table: RS_PHASES + 1 rows of RS_TAPS */
    uint32_t rs_phase;               /* position between two FIFO frames, 0.32 */
    int32_t rs_err;                  /* smoothed distance from the target, frames << 8 */
    uint32_t target, over, band;     /* frames */
    int64_t ceil_burst;              /* frames x 1e6: 4 bursts + 1 pack, at least CEIL_BURST */
    uint32_t burst;                  /* frames the writer hands over at once when a buffer comes back: pull_packs
                                      * packs; the FIFO level swings by that much */
    uint64_t last_media_us;

    /* ceiling (token bucket, frames x 1e6) */
    int64_t tok;
    uint64_t tok_at;
    int ceil_refill;                 /* pull mode: wait until tok >= d->burst before resuming */

    /* counters: total, and since the last STAT line (_p) */
    unsigned long opens, open_fails, fails_row, closes_idle, reopen_broken;
    unsigned long underruns, trims, overflows, drops, inserts, restarts, ceil_waits, wake_signals;
    uint64_t silence_frames, trim_frames, overflow_frames, pushed, written;
    unsigned long under_p, drops_p, inserts_p, trims_p, ceil_waits_p;
    uint64_t pushed_p, written_p, silence_p;
    uint32_t lvl_min_p, lvl_max_p;
    uint64_t lvl_sum_p, lvl_n_p;
    uint64_t blocked_max_p;          /* longest write, us */
    uint64_t stat_at;
    /* clock comparison from the session's first STAT on (the start's priming and buffer fill left out): the
     * phone's frames between two packet arrivals, the DSP's between two buffer returns, the drift taken out */
    int base_set;
    uint64_t base_t, base_push_t, base_pushed, base_written, base_ret_t, base_ret_written;
    uint64_t ret_t, ret_written;     /* the last write that waited for a buffer: when it got one, frames before it */
    long base_adj;
    int query_misses;
    int stall_logged;
    uint64_t stall_us;
    /* AAC-LC units for the DSP's decoder */
    struct dra_aac *aac;
    int units;                       /* what the media is now: 1 units (aac), 0 frames (the FIFO) */
    unsigned long codec_gen;         /* counts each change of units or of their rate */
    unsigned long open_gen;          /* codec_gen of the open session */
    unsigned long aac_bad;
    uint64_t quiet_frames;           /* media frames in a row under QUIET_PEAK (underrun silence not counted) */
    int quiet_logged;
};

static uint32_t ms_frames(int ms) { return (uint32_t)ms * (DRA_RATE / 1000u); }
static unsigned long frames_ms(uint64_t f) { return (unsigned long)(f * 1000u / DRA_RATE); }

/* d->lock held */
static void fifo_drop(struct dra_out *d, uint32_t n)
{
    d->f_r += n;
}

/* d->lock held: room for n more frames, dropping the oldest if the FIFO is full. */
static void fifo_room(struct dra_out *d, uint32_t n)
{
    uint32_t level = d->f_w - d->f_r;
    if (level + n > FIFO_FRAMES) {
        uint32_t k = level + n - FIFO_FRAMES;
        fifo_drop(d, k);
        d->overflows++;
        d->overflow_frames += k;
        if (d->overflows == 1 || d->overflows % 100 == 0)
            LOGW(TAG, "[audio-dra300.overflow] FIFO full (%u ms): %u oldest frames dropped (%lu times, %lu ms "
                      "in all; the writer is not taking them)",
                 (unsigned)frames_ms(FIFO_FRAMES), (unsigned)k, d->overflows, frames_ms(d->overflow_frames));
    }
}

/* d->lock held, after frames were added: the level is smoothed here, at the phone's packets (evenly spread in
 * time, so the writer's bursts in pull mode do not bias it), and a late burst far above the target is cut back. */
static void fifo_trim(struct dra_out *d, uint32_t added, uint64_t now)
{
    uint32_t level = d->f_w - d->f_r;
    if (d->primed)   /* the middle of the packet: half way between the level before and after it */
        d->ema += ((int32_t)((level - added / 2) << 8) - d->ema) >> EMA_SHIFT;
    if (d->primed && level > d->target + d->burst + d->over) {
        uint32_t k = level - d->target;
        fifo_drop(d, k);
        d->trims++;
        d->trims_p++;
        d->trim_frames += k;
        d->ema = (int32_t)(d->target << 8);
        d->trim_settle_at = now + TRIM_SETTLE_US;
        if (d->trims <= 5 || d->trims % 50 == 0)   /* (every packet while no session is open) */
            LOGW(TAG, "[audio-dra300.late_burst] %lu ms queued, over the target %lu ms + %lu: the oldest %lu ms "
                      "dropped (trim %lu)",
                 frames_ms(level), frames_ms(d->target), frames_ms(d->burst + d->over), frames_ms(k), d->trims);
    }
}

/* d->lock held: wake the writer only when closed and parked (want_open 0 -> 1). Signaling while open
 * spuriously wakes a ceiling_wait() sleeper on every incoming packet (~135/s) and preempts ap-audio;
 * stop and restart signal d->cond directly. */
static void wake(struct dra_out *d)
{
    if (!d->h && !d->want_open) {
        d->want_open = 1;
        d->wake_signals++;
        pthread_cond_signal(&d->cond);
    }
}

/* d->lock held: the media is now access units (units 1, at rate) or frames. A change drops what is queued; the writer
 * sees it and opens decoder 3 again for it. */
static void media_codec(struct dra_out *d, int units, int rate)
{
    if (d->units == units && (!units || d->aac->rate == rate))
        return;
    d->units = units;
    d->codec_gen++;
    d->f_r = d->f_w;
    d->primed = 0;
    d->reprime_from_underrun = 0;
    d->trim_settle_at = 0;
    if (units)
        dra_aac_set_rate(d->aac, rate);
    else
        dra_aac_clear(d->aac);
}

int dra_out_takes_aac(const struct dra_out *d, int rate) { return d && dra300_aac_format_ok(rate, 2); }

/* d->lock held. What the unit queue did since the counts (trims, overflows, underruns) were taken, logged as the PCM's
 * events are. A dry queue is also the end of the media when the phone pauses: not a warning. */
static void aac_events(struct dra_out *d, unsigned long trims, unsigned long overflows, unsigned long underruns)
{
    const struct dra_aac *q = d->aac;
    if (q->overflows != overflows && (q->overflows == 1 || q->overflows % 100 == 0))
        LOGW(TAG, "[audio-dra300.aac_overflow] unit queue full: the oldest unit dropped (%lu times; the writer is not "
                  "taking them)", q->overflows);
    if (q->trims != trims && (q->trims <= 5 || q->trims % 50 == 0))
        LOGW(TAG, "[audio-dra300.aac_late_burst] units queued over the target %lu ms: the oldest dropped (trim %lu)",
             (unsigned long)(q->target_us / 1000u), q->trims);
    if (q->underruns != underruns && (q->underruns == 1 || q->underruns % 50 == 0))
        LOGI(TAG, "unit queue dry (the phone paused, or its units are late): silence until %lu ms are queued again "
                  "(underrun %lu)",
             (unsigned long)(q->target_us / 1000u), q->underruns);
}

void dra_out_push_aac(struct dra_out *d, int rate, const uint8_t *au, size_t len)
{
    size_t n;
    unsigned long trims, overflows;
    if (!dra_out_takes_aac(d, rate))
        return;
    n = dra_aac_unit_check(au, len);
    pthread_mutex_lock(&d->lock);
    trims = d->aac->trims;
    overflows = d->aac->overflows;
    if (au && !n) {
        d->aac_bad++;
        if (d->aac_bad == 1 || d->aac_bad % 100 == 0)
            LOGW(TAG, "[audio-dra300.aac_unit] unit of %lu bytes starting %02x is no whole AAC-LC stereo unit: a silent "
                      "one goes out (%lu so far)", (unsigned long)len, len ? au[0] : 0, d->aac_bad);
    }
    media_codec(d, 1, rate);
    d->last_media_us = g_dra_now();
    dra_aac_put(d->aac, n ? au : NULL, n, d->last_media_us);
    aac_events(d, trims, overflows, d->aac->underruns);
    wake(d);
    pthread_mutex_unlock(&d->lock);
}

void dra_out_push_be(struct dra_out *d, const uint8_t *be, size_t frames, int channels)
{
    size_t i;
    if (!d || !be || !frames || (channels != 1 && channels != 2))
        return;
    pthread_mutex_lock(&d->lock);
    if (frames > FIFO_FRAMES)
        frames = FIFO_FRAMES;           /* (the caller's packets are far smaller) */
    media_codec(d, 0, 0);
    fifo_room(d, (uint32_t)frames);
    for (i = 0; i < frames; i++) {
        const uint8_t *l = be + (size_t)channels * 2 * i, *r = channels == 2 ? l + 2 : l;
        int16_t *o = d->fifo + 2 * ((d->f_w + (uint32_t)i) & (FIFO_FRAMES - 1));
        o[0] = (int16_t)(uint16_t)(l[0] << 8 | l[1]);
        o[1] = (int16_t)(uint16_t)(r[0] << 8 | r[1]);
    }
    d->f_w += (uint32_t)frames;
    d->pushed += frames;
    d->pushed_p += frames;
    d->last_media_us = g_dra_now();
    fifo_trim(d, (uint32_t)frames, d->last_media_us);
    wake(d);
    pthread_mutex_unlock(&d->lock);
}

void dra_out_push_lr(struct dra_out *d, const int16_t *l, const int16_t *r, size_t frames)
{
    size_t i;
    if (!d || !l || !r || !frames)
        return;
    pthread_mutex_lock(&d->lock);
    if (frames > FIFO_FRAMES)
        frames = FIFO_FRAMES;
    media_codec(d, 0, 0);
    fifo_room(d, (uint32_t)frames);
    for (i = 0; i < frames; i++) {
        int16_t *o = d->fifo + 2 * ((d->f_w + (uint32_t)i) & (FIFO_FRAMES - 1));
        o[0] = l[i];
        o[1] = r[i];
    }
    d->f_w += (uint32_t)frames;
    d->pushed += frames;
    d->pushed_p += frames;
    d->last_media_us = g_dra_now();
    fifo_trim(d, (uint32_t)frames, d->last_media_us);
    wake(d);
    pthread_mutex_unlock(&d->lock);
}

void dra_out_restart(struct dra_out *d, const char *why)
{
    uint32_t level;
    if (!d)
        return;
    pthread_mutex_lock(&d->lock);
    level = d->f_w - d->f_r;
    if (d->units) {
        level = (uint32_t)((uint64_t)dra_aac_level_us(d->aac) * DRA_RATE / 1000000u);
        dra_aac_clear(d->aac);
    }
    d->f_r = d->f_w;
    d->primed = 0;
    d->reprime_from_underrun = 0;
    d->trim_settle_at = 0;
    d->rs_phase = 0;
    d->restarts++;
    d->flush_req = 1;
    pthread_cond_signal(&d->cond);
    pthread_mutex_unlock(&d->lock);
    LOGI(TAG, "media restart (%s): %lu ms queued dropped, primes %lu ms again", why ? why : "?",
         frames_ms(level), frames_ms(d->target));
}

/* ---------------- one pack (d->lock held) ---------------- */

/* The phone's clock and the DSP's are a few hundred ppm apart. Dropping or repeating single frames to make up for it
 * is audible: at 250 ppm 12 times a second, with an error 27 dB under a 1 kHz tone and as loud as one of 18 kHz.
 * So the music is resampled to the DSP's clock: RS_TAPS taps of a Blackman windowed sinc, at a rate that follows the
 * FIFO level. Rows: the position between two frames, 0 to 1. NULL without memory (then the frames go out as they are). */
static float *rs_table(void)
{
    const double pi = 3.14159265358979324;
    float *t = malloc((RS_PHASES + 1) * RS_TAPS * sizeof(float)), *c = t;
    int p, k;
    for (p = 0; t && p <= RS_PHASES; p++, c += RS_TAPS) {
        double f = (double)p / RS_PHASES, sum = 0, v[RS_TAPS];
        for (k = 0; k < RS_TAPS; k++) {
            double x = k - (RS_TAPS / 2 - 1) - f, a = 2 * pi * (x + RS_TAPS / 2) / RS_TAPS;
            v[k] = (fabs(x) < 1e-9 ? 1.0 : sin(pi * x) / (pi * x)) * (0.42 - 0.5 * cos(a) + 0.08 * cos(2 * a));
            sum += v[k];
        }
        for (k = 0; k < RS_TAPS; k++)
            c[k] = (float)(v[k] / sum);
    }
    return t;
}

static int16_t s16_sat(float v)
{
    int32_t i = (int32_t)(v >= 0 ? v + 0.5f : v - 0.5f);
    return (int16_t)(i > 32767 ? 32767 : i < -32768 ? -32768 : i);
}

/* d->lock held, the FIFO holds DRA_PACK_FRAMES + RS_SPARE: one pack at 1 + r FIFO frames per output frame. */
static void media_resample(struct dra_out *d, int16_t *out)
{
    float x[2 * (DRA_PACK_FRAMES + RS_TAPS + 4)];
    int32_t max = (int32_t)ms_frames(RS_ERR_MS), err = (d->ema >> 8) - (int32_t)d->target, r, moved;
    int64_t pos = d->rs_phase;
    uint32_t i, n;
    if (err > max)
        err = max;
    if (err < -max)
        err = -max;
    d->rs_err += (err * 256 - d->rs_err) >> RS_SHIFT;
    r = (int32_t)((int64_t)d->rs_err * (int64_t)((1ull << 32) / (DRA_RATE * RS_BACK_S)) / 256);   /* 0.32 */
    for (i = 0; i < DRA_PACK_FRAMES + RS_TAPS + 4; i++) {   /* the frames before f_r are the ones played last */
        const int16_t *s = d->fifo + 2 * ((d->f_r + i - RS_TAPS / 2) & (FIFO_FRAMES - 1));
        x[2 * i] = s[0];
        x[2 * i + 1] = s[1];
    }
    for (n = 0; n < DRA_PACK_FRAMES; n++, pos += r) {
        uint32_t f = (uint32_t)pos;
        const float *in = x + 2 * ((int32_t)n + (int32_t)(pos >> 32) + 1), *a, *b;
        float g = (float)(int32_t)(f % (0xffffffffu / RS_PHASES + 1)) * (RS_PHASES / 4294967296.0f);
        float l0 = 0, l1 = 0, r0 = 0, r1 = 0;
        if (!d->rs) {
            out[2 * n] = (int16_t)in[RS_TAPS - 2];
            out[2 * n + 1] = (int16_t)in[RS_TAPS - 1];
            continue;
        }
        a = d->rs + f / (0xffffffffu / RS_PHASES + 1) * RS_TAPS;
        b = a + RS_TAPS;
        for (i = RS_TAPS; i; i--) {
            float lv = *in++, rv = *in++, ca = *a++, cb = *b++;
            l0 += lv * ca;
            r0 += rv * ca;
            l1 += lv * cb;
            r1 += rv * cb;
        }
        out[2 * n] = s16_sat(l0 + g * (l1 - l0));
        out[2 * n + 1] = s16_sat(r0 + g * (r1 - r0));
    }
    moved = (int32_t)(pos >> 32);
    d->rs_phase = (uint32_t)pos;
    fifo_drop(d, (uint32_t)((int32_t)DRA_PACK_FRAMES + moved));
    if (moved > 0) {
        d->drops += (unsigned long)moved;
        d->drops_p += (unsigned long)moved;
    } else if (moved < 0) {
        d->inserts += (unsigned long)-moved;
        d->inserts_p += (unsigned long)-moved;
    }
}

/* Media frames for one pack: from the FIFO (resampled to the DSP's clock) or
 * silence. Returns the frames of media in out (the rest is zero). */
static uint32_t media_take(struct dra_out *d, int16_t *out, uint64_t now)
{
    uint32_t level = d->f_w - d->f_r, i;
    memset(out, 0, sizeof(int16_t) * 2 * DRA_PACK_FRAMES);
    if (!d->primed) {
        /* the writer looks once per burst, so the level is between the target and a burst more when it starts;
         * after the first burst it swings from there a burst down: on average at the target */
        uint32_t start = d->target;
        int trimmed = 0;
        if (level < start)
            return 0;
        if (level > start + d->burst + d->band) {
            /* more than the writer's wait can explain: a held-back burst after a gap, or what came while no
             * session was open. Starts at the newest target + half a burst (the rest would only add latency). */
            uint32_t cut = level - (start + d->burst / 2);
            fifo_drop(d, cut);
            d->trims++;
            d->trims_p++;
            d->trim_frames += cut;
            if (d->trims <= 5 || d->trims % 50 == 0)
                LOGW(TAG, "[audio-dra300.late_burst] %lu ms queued at the start: the oldest %lu ms dropped, plays the "
                          "newest %lu ms (trim %lu)",
                     frames_ms(level), frames_ms(cut), frames_ms(start + d->burst / 2), d->trims);
            level = start + d->burst / 2;
            trimmed = 1;
        }
        d->primed = 1;
        d->ema = (int32_t)(d->target << 8);
        d->rs_phase = 0;
        if (trimmed || d->reprime_from_underrun)
            d->trim_settle_at = now + TRIM_SETTLE_US;
        d->reprime_from_underrun = 0;
    }
    if (d->trim_settle_at && now >= d->trim_settle_at) {
        d->trim_settle_at = 0;
        if (level > d->target + d->burst / 2 + 5u * d->band) {
            uint32_t keep = d->target + d->burst / 2;
            uint32_t cut = level - keep;
            fifo_drop(d, cut);
            d->trims++;
            d->trims_p++;
            d->trim_frames += cut;
            d->ema = (int32_t)(d->target << 8);
            d->rs_phase = 0;
            if (d->trims <= 5 || d->trims % 50 == 0)
                LOGW(TAG, "[audio-dra300.late_burst] %lu ms queued after burst settled: the oldest %lu ms dropped "
                          "(trim %lu)",
                     frames_ms(level), frames_ms(cut), d->trims);
            level = keep;
        }
    }
    if (level < DRA_PACK_FRAMES + RS_SPARE) {
        /* underrun: what is there, then silence; primes again */
        if (level > DRA_PACK_FRAMES)
            level = DRA_PACK_FRAMES;
        for (i = 0; i < level; i++) {
            const int16_t *s = d->fifo + 2 * ((d->f_r + i) & (FIFO_FRAMES - 1));
            out[2 * i] = s[0];
            out[2 * i + 1] = s[1];
        }
        fifo_drop(d, level);
        d->primed = 0;
        d->reprime_from_underrun = 1;
        d->trim_settle_at = 0;
        d->underruns++;
        d->under_p++;
        if (d->underruns == 1 || d->underruns % 50 == 0)
            LOGW(TAG, "[audio-dra300.underrun] FIFO dry (%u frames left for a pack of %u): silence until %lu ms "
                      "are queued again (underrun %lu)",
                 (unsigned)level, (unsigned)DRA_PACK_FRAMES, frames_ms(d->target), d->underruns);
        return level;
    }
    media_resample(d, out);
    return DRA_PACK_FRAMES;
}

/* d->lock held: a whole pack of media. A run of it under QUIET_PEAK is logged once it reaches QUIET_LOG_MS, and
 * again when sound comes back, at the time the pack goes to decoder 3 (heard after the DSP's queue). */
static void quiet_track(struct dra_out *d, const int16_t *out)
{
    int peak = 0;
    uint32_t i;
    for (i = 0; i < 2u * DRA_PACK_FRAMES; i++) {
        int v = out[i] < 0 ? -(int)out[i] : out[i];
        if (v > peak)
            peak = v;
    }
    if (peak < QUIET_PEAK) {
        d->quiet_frames += DRA_PACK_FRAMES;
        if (!d->quiet_logged && d->quiet_frames >= ms_frames(QUIET_LOG_MS)) {
            d->quiet_logged = 1;
            LOGI(TAG, "media quiet: the phone's music has peaked under %d for %lu ms", QUIET_PEAK,
                 frames_ms(d->quiet_frames));
        }
        return;
    }
    if (d->quiet_logged)
        LOGI(TAG, "media sound again after %lu ms quiet (peak %d)", frames_ms(d->quiet_frames), peak);
    d->quiet_frames = 0;
    d->quiet_logged = 0;
}

/* One pack of output: media (or silence). */
static void dra_fill(struct dra_out *d, int16_t *out, uint64_t now)
{
    uint32_t level = d->f_w - d->f_r, gm;
    if (level < d->lvl_min_p)
        d->lvl_min_p = level;
    if (level > d->lvl_max_p)
        d->lvl_max_p = level;
    d->lvl_sum_p += level;
    d->lvl_n_p++;
    gm = media_take(d, out, now);
    if (gm < DRA_PACK_FRAMES) {
        d->silence_frames += DRA_PACK_FRAMES - gm;
        d->silence_p += DRA_PACK_FRAMES - gm;
    } else {
        quiet_track(d, out);
    }
}

/* ---------------- writer thread ---------------- */

/* d->lock held: microseconds until the next pack or (once clamped) burst may go (0: now). */
static uint64_t ceiling_wait(struct dra_out *d, uint64_t now)
{
    int64_t pack = (int64_t)DRA_PACK_FRAMES * 1000000;
    int64_t need;
    d->tok += (int64_t)(now - d->tok_at) * CEIL_RATE;
    d->tok_at = now;
    if (d->tok > d->ceil_burst)
        d->tok = d->ceil_burst;
    if (d->ceil_refill) {
        need = (int64_t)d->burst * 1000000;
        if (d->tok < need)
            return (uint64_t)((need - d->tok) / CEIL_RATE) + 1;
        d->ceil_refill = 0;
        return 0;
    }
    if (d->tok >= pack)
        return 0;
    d->ceil_refill = 1;
    need = (int64_t)d->burst * 1000000;
    return (uint64_t)((need - d->tok) / CEIL_RATE) + 1;
}

/* d->lock held: waits at most us for a wake (the host test replaces it to run its own clock). */
static void cond_wait_real(struct dra_out *d, uint64_t us)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    ts.tv_sec += (time_t)(us / 1000000u);
    ts.tv_nsec += (long)(us % 1000000u) * 1000L;
    if (ts.tv_nsec >= 1000000000L) {
        ts.tv_sec++;
        ts.tv_nsec -= 1000000000L;
    }
    pthread_cond_timedwait(&d->cond, &d->lock, &ts);
}
static void (*g_dra_wait)(struct dra_out *d, uint64_t us) = cond_wait_real;

static void set_state(int st)
{
    pthread_mutex_lock(&g_dra_glock);
    g_dra_state = st;
    pthread_mutex_unlock(&g_dra_glock);
}

static void handles(int delta)
{
    pthread_mutex_lock(&g_dra_glock);
    g_dra_handles += delta;
    pthread_mutex_unlock(&g_dra_glock);
}

/* d->lock held on entry and exit; dropped around the backend call. */
static void session_close(struct dra_out *d, int play_out_ms, const char *why)
{
    void *h = d->h;
    d->h = NULL;
    pthread_mutex_unlock(&d->lock);
    d->be->close(h, play_out_ms);
    handles(-1);
    pthread_mutex_lock(&d->lock);
    LOGI(TAG, "decoder 3 session closed (%s)", why);
}

/* ppm off 48 kHz of frames in us (0 if too short to say) */
static long ppm_of(uint64_t frames, uint64_t us)
{
    int64_t want = (int64_t)us * (DRA_RATE / 1000), got = (int64_t)frames * 1000;   /* frames x 1000 */
    if (us < 1000000u)
        return 0;
    return (long)((got - want) * 1000000 / want);
}

static void stat_line(struct dra_out *d, uint64_t now, const struct dra300_pcm_stats *st, int q)
{
    uint64_t span = now - d->stat_at;
    long adj = (long)d->drops - (long)d->inserts;
    if (!d->base_set) {
        d->base_set = 1;
        d->base_t = now;
        d->base_push_t = d->last_media_us;
        d->base_pushed = d->pushed;
        d->base_written = d->written;
        d->base_ret_t = d->ret_t;
        d->base_ret_written = d->ret_written;
        d->base_adj = adj;
    }
    LOGI(TAG, "STAT %lu ms: queue avg %lu ms (min %lu, max %lu, target %lu, smoothed %ld); phone %lu frames, DSP took "
              "%lu, longest write %lu ms, ceiling waits %lu; underruns %lu, silence %lu ms; drift -%lu/+%lu frames; "
              "trims %lu; clocks over %lu s: phone %+ld ppm, DSP %+ld ppm, corrected %+ld ppm; DSP %s "
              "level %u consumed %u, audio out %d, %lu buffers with it",
         (unsigned long)(span / 1000u), d->lvl_n_p ? frames_ms(d->lvl_sum_p / d->lvl_n_p) : 0ul,
         d->lvl_n_p ? frames_ms(d->lvl_min_p) : 0ul, frames_ms(d->lvl_max_p), frames_ms(d->target),
         (long)frames_ms((uint64_t)(d->ema > 0 ? d->ema >> 8 : 0)), (unsigned long)d->pushed_p,
         (unsigned long)d->written_p, (unsigned long)(d->blocked_max_p / 1000u), d->ceil_waits_p, d->under_p,
         frames_ms(d->silence_p), d->drops_p, d->inserts_p, d->trims_p,
         (unsigned long)((now - d->base_t) / 1000000u),
         d->last_media_us > d->base_push_t ? ppm_of(d->pushed - d->base_pushed, d->last_media_us - d->base_push_t) : 0,
         d->ret_t > d->base_ret_t ? ppm_of(d->ret_written - d->base_ret_written, d->ret_t - d->base_ret_t)
                                  : ppm_of(d->written - d->base_written, now - d->base_t),
         d->written > d->base_written && now - d->base_t >= 1000000u
             ? (long)((adj - d->base_adj) * 1000000ll / (long long)(d->written - d->base_written))
             : 0,
         q == DRA300_OK ? "time info" : q == 1 ? "not asked" : dra300_pcm_strerror(q),
         (unsigned)st->dsp_level, (unsigned)st->dsp_consumed, st->audio_out, (unsigned long)st->buffers_with_dsp);
    d->stat_at = now;
    d->under_p = d->drops_p = d->inserts_p = d->trims_p = d->ceil_waits_p = 0;
    d->pushed_p = d->written_p = d->silence_p = 0;
    d->lvl_min_p = 0xffffffffu;
    d->lvl_max_p = 0;
    d->lvl_sum_p = d->lvl_n_p = 0;
    d->blocked_max_p = 0;
}

static void open_failed(struct dra_out *d, uint64_t now, uint64_t *retry_at, const char *code, const char *what)
{
    uint64_t delay = (uint64_t)RETRY_MIN_MS << (d->fails_row < 4 ? d->fails_row : 4);
    if (delay > RETRY_MAX_MS)
        delay = RETRY_MAX_MS;
    d->fails_row++;
    d->open_fails++;
    set_state(d->fails_row >= OPEN_FAILS ? CPL_AUDIO_DRA300_FAILED : CPL_AUDIO_DRA300_RETRY);
    *retry_at = now + delay * 1000u;
    /* After OPEN_FAILS only new media asks for the next try (still at most every RETRY_MAX_MS). */
    if (d->fails_row >= OPEN_FAILS)
        d->want_open = 0;
    LOGE(TAG, "[audio-dra300.%s] decoder 3 %s (%lu in a row, %lu in all): no CarPlay sound; tried again in %lu ms%s",
         code, what, d->fails_row, d->open_fails, (unsigned long)delay,
         d->fails_row >= OPEN_FAILS ? " (with the next packet); there is no other sound path, the picture goes on" : "");
}

/* ---------------- access units to the DSP's decoder (d->lock held) ---------------- */

/* d->lock held: why the DSP consumed nothing, as far as its answer and the writer tell (one line, at the failure). */
static void aac_stall_detail(const struct dra_out *d, const struct dra300_pcm_stats *st, uint64_t now)
{
    const struct dra_aac *q = d->aac;
    const uint32_t kept = q->sent_n < DRA_AAC_AHEAD_UNITS ? q->sent_n : DRA_AAC_AHEAD_UNITS;
    uint32_t k, bytes = 0, packs = 0, small = 0xffffffffu, big = 0;
    for (k = 1; k <= kept; k++) {   /* the newest units sent since the START or flush */
        const uint32_t size = q->sent_size[(q->sent_n - k) % DRA_AAC_SLOTS];
        bytes += size;
        packs += DRA300_PACK_HDR + ((size + 3u) & ~3u) + q->sent_pad[(q->sent_n - k) % DRA_AAC_SLOTS];
        small = size < small ? size : small;
        big = size > big ? size : big;
    }
    LOGW(TAG, "[audio-dra300.aac_stall] DSP: level %u, consumed %u, decoded %u, output %d, %d buffers with it (%u B), "
              "its range +%u; sent since the START or flush %lu units %llu B (%s), not consumed %lld B; the newest %u: %u B "
              "(%u..%u), %u B in packs and zeros; ahead %u ms, queued %u ms, %s, %llu ms since the START or flush",
         (unsigned)st->dsp_level, (unsigned)st->dsp_consumed, (unsigned)st->dsp_decoded, st->audio_out,
         st->buffers_with_dsp, (unsigned)st->with_dsp_bytes, (unsigned)(st->stream_bytes % DRA300_RANGE),
         (unsigned long)q->sent_n, (unsigned long long)q->sent_bytes, q->cons_set ? "base taken" : "no base",
         q->cons_set ? (long long)q->sent_bytes - (long long)(uint32_t)(st->dsp_consumed - q->cons_base) : -1ll, kept,
         bytes, kept ? small : 0u, big, packs, dra_aac_ahead_us(q, now) / 1000u, dra_aac_level_us(q) / 1000u,
         q->playing ? "played" : "not seen to play", (unsigned long long)((now - q->flushed_at) / 1000u));
}

/* d->lock held, let go meanwhile. NULL, or why the session is lost. Updates *nowp. */
static const char *aac_query(struct dra_out *d, uint64_t *nowp)
{
    struct dra300_pcm_stats st;
    void *h = d->h;
    int q;
    memset(&st, 0, sizeof(st));
    pthread_mutex_unlock(&d->lock);
    q = d->be->query(h, QUERY_MS, &st);
    pthread_mutex_lock(&d->lock);
    *nowp = g_dra_now();
    if (q != DRA300_OK) {
        d->aac->query_at = *nowp;
        return ++d->query_misses >= QUERY_MISSES ? "its time info stays unanswered" : NULL;
    }
    d->query_misses = 0;
    switch (dra_aac_time_info(d->aac, &st, *nowp)) {
    case DRA_AAC_STALLED:
        aac_stall_detail(d, &st, *nowp);
        return "it has units and consumes none";
    case DRA_AAC_DROPPED:
        if (d->aac->dsp_drops <= 5 || d->aac->dsp_drops % 50 == 0)
            LOGW(TAG, "[audio-dra300.aac_dsp_dropped] the DSP's decoder dropped its input (%lu times): a gap of up to %u "
                      "ms in the music; level %u, consumed %u",
                 d->aac->dsp_drops, DRA_AAC_AHEAD_UNITS * d->aac->unit_us / 1000u, (unsigned)st.dsp_level,
                 (unsigned)st.dsp_consumed);
        break;
    case DRA_AAC_OK:
        break;
    }
    if (d->fails_row && d->aac->consuming) {
        LOGI(TAG, "the DSP decodes units again after %lu failures in a row", d->fails_row);
        d->fails_row = 0;
        set_state(CPL_AUDIO_DRA300);
    }
    return NULL;
}

/* One unit, or the wait until one may go. unit, *pend: the one not taken yet. NULL, or why the session is lost. */
static const char *aac_step(struct dra_out *d, uint8_t *unit, size_t *pend, uint64_t *nowp)
{
    const uint64_t now = *nowp;
    void *h = d->h;
    int r, wait_ms;
    if (!*pend) {
        const uint64_t w = dra_aac_wait(d->aac, now);
        if (dra_aac_query_due(d->aac, now))
            return aac_query(d, nowp);
        if (w) {
            g_dra_wait(d, w);
            *nowp = g_dra_now();
            return NULL;
        }
        const unsigned long trims = d->aac->trims, underruns = d->aac->underruns;
        *pend = dra_aac_next(d->aac, unit);
        aac_events(d, trims, d->aac->overflows, underruns);
    } else if (d->stall_us && now - d->aac->query_at >= DRA_AAC_QUERY_US) {
        /* its input full, the unit waiting (a burst's too): still a time info every DRA_AAC_QUERY_US */
        return aac_query(d, nowp);
    }
    {   /* a full input waited for no longer than to the next time info */
        const uint64_t due = d->aac->query_at + DRA_AAC_QUERY_US;
        const uint64_t left_ms = due > now ? (due - now + 999u) / 1000u : 1u;
        wait_ms = left_ms < (uint64_t)WRITE_WAIT_MS ? (int)left_ms : WRITE_WAIT_MS;
    }
    {   /* a buffer that ends in silence completes the DSP's range: the music before it is not held back, and the
         * silence keeps it fed (dra300_pcm.h DRA300_RANGE) */
        const int pad = dra_aac_is_silence(unit, *pend);
        uint32_t pad_bytes = 0;
        pthread_mutex_unlock(&d->lock);
        r = d->be->write_unit(h, unit, *pend, wait_ms, pad, &pad_bytes);
        pthread_mutex_lock(&d->lock);
        *nowp = g_dra_now();
        if (r > 0)
            dra_aac_sent(d->aac, *pend, pad_bytes, *nowp);
    }
    if (r > 0) {
        *pend = 0;
        d->stall_us = 0;
        return NULL;
    }
    if (r != DRA300_E_TIMEOUT)
        return dra300_pcm_strerror(r);
    d->stall_us += (uint64_t)wait_ms * 1000u;
    return d->stall_us >= (uint64_t)STALL_MS * 1000u ? "it gives no buffer back" : NULL;
}

static void *writer_main(void *arg)
{
    struct dra_out *d = arg;
    int16_t buf[2 * DRA_PACK_FRAMES];
    uint8_t unit[DRA300_AAC_UNIT_MAX];
    size_t pend = 0, off = 0;            /* what is left of buf (frames) or unit (bytes) */
    uint64_t retry_at = 0;
#ifdef __QNXNTO__
    {
        struct sched_param sp;
        int policy, rc;
        pthread_getschedparam(pthread_self(), &policy, &sp);
        sp.sched_priority = WRITER_PRIO;
        rc = pthread_setschedparam(pthread_self(), SCHED_RR, &sp);
        pthread_getschedparam(pthread_self(), &policy, &sp);
        if (rc)
            LOGW(TAG, "writer priority %d not set (%d): runs at %d", WRITER_PRIO, rc, sp.sched_priority);
        else
            LOGI(TAG, "writer priority %d (policy %d)", sp.sched_priority, policy);
    }
#endif
    pthread_mutex_lock(&d->lock);
    uint64_t cached_now = 0;
    int have_now = 0;
    while (!d->stop) {
        uint64_t now = have_now ? cached_now : g_dra_now(), w;
        long r;
        have_now = 0;
        if (d->h && d->open_gen != d->codec_gen) {
            session_close(d, 0, d->units ? "the media is AAC units now" : "the media is PCM now");
            pend = 0;
            d->want_open = 1;
            continue;
        }
        if (!d->h) {
            void *h;
            int units, rate;
            if (!d->want_open) {
                pthread_cond_wait(&d->cond, &d->lock);
                continue;
            }
            if (now < retry_at) {
                g_dra_wait(d, retry_at - now);
                continue;
            }
            units = d->units;
            rate = units ? d->aac->rate : DRA_RATE;
            d->open_gen = d->codec_gen;
            pthread_mutex_unlock(&d->lock);
            h = units ? d->be->open_aac(&d->cfg, rate) : d->be->open(&d->cfg);
            pthread_mutex_lock(&d->lock);
            now = g_dra_now();
            if (!h) {
                open_failed(d, now, &retry_at, "open_failed", "open failed");
                continue;
            }
            handles(1);
            d->h = h;
            d->want_open = 0;
            d->flush_req = 0;          /* nothing of this session was sent yet */
            d->opens++;
            if (!units || !d->fails_row) {   /* units again after a failure: first it must consume some (aac_query) */
                d->fails_row = 0;
                set_state(CPL_AUDIO_DRA300);
            }
            d->primed = 0;
            d->reprime_from_underrun = 0;
            d->trim_settle_at = 0;
            d->query_misses = 0;
            d->tok = d->ceil_burst;
            d->tok_at = now;
            d->ceil_refill = 0;
            d->stat_at = now;
            d->base_set = 0;
            d->ret_t = 0;
            d->stall_us = 0;
            pend = 0;
            if (units) {
                dra_aac_started(d->aac, now);
                LOGI(TAG, "decoder 3 open %lu (%s): it decodes the phone's AAC-LC units itself, %d Hz; target %lu ms, up "
                          "to %lu ms more in the DSP", d->opens, d->be->name, rate,
                     (unsigned long)(d->aac->target_us / 1000u),
                     (unsigned long)(DRA_AAC_AHEAD_UNITS * d->aac->unit_us / 1000u));
                continue;
            }
            LOGI(TAG, "decoder 3 open %lu (%s, pull mode): %lu ms queued, target %lu ms", d->opens, d->be->name,
                 frames_ms(d->f_w - d->f_r), frames_ms(d->target));
            continue;
        }
        if (d->flush_req) {
            void *h = d->h;
            d->flush_req = 0;
            d->ceil_refill = 0;
            pend = 0;
            pthread_mutex_unlock(&d->lock);
            d->be->flush(h);
            pthread_mutex_lock(&d->lock);
            /* The DSP is empty again, as after an open, and what it dropped was paid for out of the credit: the
             * credit is full again too. Without that a DSP faster than CEIL_RATE got one pull buffer at a time
             * after a FLUSH and ran dry between them until its gaps had paid the credit back (seconds). */
            d->tok = d->ceil_burst;
            d->tok_at = g_dra_now();
            if (d->units)
                dra_aac_flushed(d->aac, d->tok_at);
            continue;
        }
        if (d->units) {
            const char *why;
            if (!pend && !d->aac->primed && now - d->last_media_us >= (uint64_t)d->cfg.idle_stop_ms * 1000u) {
                d->closes_idle++;
                LOGI(TAG, "idle: no media for %d ms: decoder 3 closed until the next unit (idle stop %lu)",
                     d->cfg.idle_stop_ms, d->closes_idle);
                dra_aac_clear(d->aac);
                session_close(d, CLOSE_PLAY_OUT_MS, "idle");
                continue;
            }
            why = aac_step(d, unit, &pend, &now);
            if (why) {
                d->reopen_broken++;
                LOGE(TAG, "[audio-dra300.aac_failed] AAC-LC on the DSP, after %lu units: %s: session closed, opened again",
                     d->aac->units, why);
                pend = 0;
                session_close(d, 0, "AAC-LC failed");
                d->want_open = 1;
                open_failed(d, g_dra_now(), &retry_at, "session_lost", "session lost (AAC-LC)");
                continue;
            }
            cached_now = now;
            have_now = 1;
            continue;
        }
        /* idle: nothing new for idle_stop_ms and nothing left to play (a rest below the target that never
         * primed is stale by then and dropped) */
        if (!pend && (d->f_w == d->f_r || !d->primed) && now - d->last_media_us >= (uint64_t)d->cfg.idle_stop_ms * 1000u) {
            d->closes_idle++;
            LOGI(TAG, "idle: no media for %d ms: decoder 3 closed until the next packet (idle stop %lu, "
                      "%lu ms of an unprimed rest dropped)",
                 d->cfg.idle_stop_ms, d->closes_idle, frames_ms(d->f_w - d->f_r));
            d->f_r = d->f_w;
            session_close(d, CLOSE_PLAY_OUT_MS, "idle");
            continue;
        }
        w = ceiling_wait(d, now);
        if (w) {
            d->ceil_waits++;
            d->ceil_waits_p++;
            g_dra_wait(d, w);
            continue;
        }
        if (!pend) {
            dra_fill(d, buf, now);
            pend = DRA_PACK_FRAMES;
            off = 0;
        }
        {
            void *h = d->h;
            uint64_t t0, t1;
            pthread_mutex_unlock(&d->lock);
            t0 = g_dra_now();
            r = d->be->write(h, buf + 2 * off, pend, WRITE_WAIT_MS);
            t1 = g_dra_now();
            pthread_mutex_lock(&d->lock);
            if (t1 - t0 > d->blocked_max_p)
                d->blocked_max_p = t1 - t0;
            if (t1 - t0 >= 1000u) {   /* it waited: a buffer came back (the DSP's clock) */
                d->ret_t = t1;
                d->ret_written = d->written;
            }
            now = t1;
        }
        if (r > 0) {
            off += (size_t)r;
            pend -= (size_t)r;
            d->written += (uint64_t)r;
            d->written_p += (uint64_t)r;
            d->tok -= (int64_t)r * 1000000;
            if (d->stall_logged)
                LOGI(TAG, "DSP takes data again after %lu ms", (unsigned long)(d->stall_us / 1000u));
            d->stall_us = 0;
            d->stall_logged = 0;
        } else if (r == DRA300_E_TIMEOUT || r == 0) {
            d->stall_us += (uint64_t)WRITE_WAIT_MS * 1000u;
            if (!d->stall_logged) {
                d->stall_logged = 1;
                LOGW(TAG, "[audio-dra300.dsp_stalled] no buffer back from the DSP in %d ms", WRITE_WAIT_MS);
            }
            if (d->stall_us >= (uint64_t)STALL_MS * 1000u) {
                d->reopen_broken++;
                LOGE(TAG, "[audio-dra300.dsp_stalled] the DSP took nothing for %lu ms: session closed, opened again",
                     (unsigned long)(d->stall_us / 1000u));
                d->stall_us = 0;
                d->stall_logged = 0;
                pend = 0;
                session_close(d, 0, "stalled");
                d->want_open = 1;
                open_failed(d, now, &retry_at, "session_lost", "session lost (stalled)");
                continue;
            }
        } else {
            d->reopen_broken++;
            LOGE(TAG, "[audio-dra300.write_failed] write: %s: session closed, opened again", dra300_pcm_strerror((int)r));
            pend = 0;
            session_close(d, 0, "write failed");
            d->want_open = 1;
            open_failed(d, now, &retry_at, "session_lost", "session lost (write failed)");
            continue;
        }
        if (now - d->stat_at >= STAT_US) {
            struct dra300_pcm_stats st;
            int q = 1;
            void *h = d->h;
            memset(&st, 0, sizeof(st));
            st.audio_out = -1;
            if (d->query_misses < QUERY_MISSES) {
                pthread_mutex_unlock(&d->lock);
                q = d->be->query(h, QUERY_MS, &st);
                pthread_mutex_lock(&d->lock);
                if (q == DRA300_E_TIMEOUT && ++d->query_misses == QUERY_MISSES)
                    LOGW(TAG, "0xA7 time info unanswered %d times in a row (%d ms each): not asked again in this "
                              "session", QUERY_MISSES, QUERY_MS);
                else if (q == DRA300_OK)
                    d->query_misses = 0;
            }
            stat_line(d, g_dra_now(), &st, q);
        }
    }
    /* stop: the rest of the pending pack and at most STOP_PLAY_MS more of the FIFO (as it is: no
     * priming or drift), then mmipc_writer's end of stream */
    if (d->h && d->units && d->open_gen == d->codec_gen) {
        uint32_t left = STOP_PLAY_MS * 1000u / d->aac->unit_us;
        if (!d->aac->primed)
            left = 0;
        while (pend || (left && d->aac->primed)) {
            int r;
            if (!pend) {
                left--;
                pend = dra_aac_next(d->aac, unit);
            }
            pthread_mutex_unlock(&d->lock);
            r = d->be->write_unit(d->h, unit, pend, WRITE_WAIT_MS, 0, NULL);   /* the close plays out what is sent */
            pthread_mutex_lock(&d->lock);
            if (r <= 0)
                break;
            pend = 0;
        }
        session_close(d, CLOSE_PLAY_OUT_MS, "stop");
    } else if (d->h) {
        uint32_t left = d->f_w - d->f_r;
        void *h = d->h;
        if (left > ms_frames(STOP_PLAY_MS))
            left = ms_frames(STOP_PLAY_MS);
        while (pend || left) {
            long r;
            if (!pend) {
                uint32_t i, n = left < DRA_PACK_FRAMES ? left : DRA_PACK_FRAMES;
                memset(buf, 0, sizeof(buf));
                for (i = 0; i < n; i++) {
                    const int16_t *f = d->fifo + 2 * ((d->f_r + i) & (FIFO_FRAMES - 1));
                    buf[2 * i] = f[0];
                    buf[2 * i + 1] = f[1];
                }
                fifo_drop(d, n);
                left -= n;
                pend = n;
                off = 0;
            }
            pthread_mutex_unlock(&d->lock);
            r = d->be->write(h, buf + 2 * off, pend, WRITE_WAIT_MS);
            pthread_mutex_lock(&d->lock);
            if (r <= 0)
                break;
            off += (size_t)r;
            pend -= (size_t)r;
            d->written += (uint64_t)r;
        }
        session_close(d, CLOSE_PLAY_OUT_MS, "stop");
    }
    pthread_mutex_unlock(&d->lock);
    return NULL;
}

/* ---------------- start / stop / probe ---------------- */

struct dra_out *dra_out_start(const struct dra_out_cfg *cfg)
{
    struct dra_out *d;
    pthread_condattr_t ca;
    uint16_t one = 1;
    if (!cfg)
        return NULL;
    if (cfg->pull_packs < 1 || cfg->pull_packs > DRA_PULL_PACKS_MAX) {
        LOGE(TAG, "[audio-dra300.bad_cfg] %d packs per pull buffer (1..%d): no DRA300 audio", cfg->pull_packs,
             DRA_PULL_PACKS_MAX);
        set_state(CPL_AUDIO_DRA300_FAILED);
        return NULL;
    }
    if (*(const uint8_t *)&one != 1) {
        LOGE(TAG, "[audio-dra300.byte_order] this CPU is not little-endian: the frames would go out byte-swapped; "
                  "no DRA300 audio");
        set_state(CPL_AUDIO_DRA300_FAILED);
        return NULL;
    }
    d = calloc(1, sizeof(*d));
    if (!d) {
        set_state(CPL_AUDIO_DRA300_FAILED);
        return NULL;
    }
    d->fifo = malloc(sizeof(int16_t) * 2 * FIFO_FRAMES);
    if (!d->fifo) {
        LOGE(TAG, "[audio-dra300.no_memory] FIFO (%lu KB): no DRA300 audio",
             (unsigned long)((sizeof(int16_t) * 2 * FIFO_FRAMES) / 1024u));
        free(d);
        set_state(CPL_AUDIO_DRA300_FAILED);
        return NULL;
    }
    d->rs = rs_table();
    d->cfg = *cfg;
    d->be = g_dra_be;
    d->target = ms_frames(cfg->target_ms);
    d->over = ms_frames(cfg->over_ms);
    d->band = ms_frames(BAND_MS);
    /* dra300_pcm: a pull buffer goes at pull_packs packs */
    d->burst = (uint32_t)cfg->pull_packs * DRA_PACK_FRAMES;
    {
        uint32_t cb = PULL_CEIL_BURST_MUL * d->burst + DRA_PACK_FRAMES;
        if (cb < CEIL_BURST)
            cb = CEIL_BURST;
        d->ceil_burst = (int64_t)cb * 1000000;
    }
    d->aac = dra_aac_new(cfg->target_ms, cfg->over_ms);
    if (!d->aac) {
        LOGE(TAG, "[audio-dra300.no_memory] AAC unit queue: no DRA300 audio");
        free(d->fifo);
        free(d);
        set_state(CPL_AUDIO_DRA300_FAILED);
        return NULL;
    }
    d->lvl_min_p = 0xffffffffu;
    d->want_open = 1;
    d->last_media_us = g_dra_now();
    pthread_mutex_init(&d->lock, NULL);
    pthread_condattr_init(&ca);
    pthread_condattr_setclock(&ca, CLOCK_MONOTONIC);
    pthread_cond_init(&d->cond, &ca);
    pthread_condattr_destroy(&ca);
    /* The state stays what the probe or the last open said until this writer's first open (a failed probe keeps
       FAILED, so CPPlugin's text stays until decoder 3 really opens). */
    if (pthread_create(&d->tid, NULL, writer_main, d) != 0) {
        LOGE(TAG, "[audio-dra300.no_thread] writer thread not created: no DRA300 audio");
        pthread_cond_destroy(&d->cond);
        pthread_mutex_destroy(&d->lock);
        free(d->rs);
        dra_aac_free(d->aac);
        free(d->fifo);
        free(d);
        set_state(CPL_AUDIO_DRA300_FAILED);
        return NULL;
    }
    LOGI(TAG, "DRA300 path: decoder 3, WAVE 48000 Hz 2 ch 16 bit, pull mode (%lu ms to the DSP at once, up to twice that "
              "with it); FIFO target "
              "%d ms (cut above +%lu ms), resampled to the DSP's clock%s, ceiling %d frames/s + %lu ms, idle "
              "stop %d ms",
         frames_ms(d->burst), cfg->target_ms, frames_ms(d->burst + d->over),
         d->rs ? "" : " (NOT: no memory for the table)", CEIL_RATE,
         frames_ms((uint64_t)(d->ceil_burst / 1000000)), cfg->idle_stop_ms);
    return d;
}

void dra_out_stop(struct dra_out *d)
{
    if (!d)
        return;
    pthread_mutex_lock(&d->lock);
    d->stop = 1;
    pthread_cond_signal(&d->cond);
    pthread_mutex_unlock(&d->lock);
    pthread_join(d->tid, NULL);
    LOGI(TAG, "DRA300 path stopped: %lu opens (%lu failed, %lu sessions lost, %lu idle stops); %llu ms from the phone, "
              "%llu ms to the DSP, %lu underruns (%llu ms of silence), drift -%lu/+%lu frames, %lu trims (%llu ms), "
              "%lu overflows, %lu restarts",
         d->opens, d->open_fails, d->reopen_broken, d->closes_idle, (unsigned long long)frames_ms(d->pushed),
         (unsigned long long)frames_ms(d->written), d->underruns, (unsigned long long)frames_ms(d->silence_frames),
         d->drops, d->inserts, d->trims, (unsigned long long)frames_ms(d->trim_frames), d->overflows, d->restarts);
    if (d->aac->units)
        LOGI(TAG, "AAC-LC on the DSP: %lu units from the phone (%lu lost, %lu not for the DSP), %llu bytes sent, %lu "
                  "silent units, %lu underruns, steps quiet -%lu/+%lu forced -%lu/+%lu, %lu trims, %lu overflows, %lu "
                  "ADTS look-alikes held back, the DSP dropped its input %lu times",
             d->aac->units, d->aac->lost, d->aac_bad,
             (unsigned long long)d->aac->bytes, d->aac->silent, d->aac->underruns, d->aac->quiet_drops,
             d->aac->quiet_inserts, d->aac->forced_drops, d->aac->forced_inserts, d->aac->trims, d->aac->overflows,
             d->aac->sync_guards, d->aac->dsp_drops);
    pthread_cond_destroy(&d->cond);
    pthread_mutex_destroy(&d->lock);
    free(d->rs);
    dra_aac_free(d->aac);
    free(d->fifo);
    free(d);
}

int dra_out_probe(const struct dra_out_cfg *cfg)
{
    void *h;
    int busy;
    if (!cfg)
        return -1;
    pthread_mutex_lock(&g_dra_glock);
    busy = g_dra_handles;
    pthread_mutex_unlock(&g_dra_glock);
    if (busy) {
        LOGI(TAG, "probe: decoder 3 is open in this process already: taken as working");
        return 0;
    }
    LOGI(TAG, "probe: opening decoder 3 (pull mode) to see whether it works");
    h = g_dra_be->open(cfg);
    if (!h) {
        set_state(CPL_AUDIO_DRA300_FAILED);
        LOGE(TAG, "[audio-dra300.probe_failed] decoder 3 did not open or start (dra300 lines above): no CarPlay sound "
                  "until it opens (tried again with the media; there is no other sound path, the picture goes on)");
        return -1;
    }
    g_dra_be->close(h, 0);
    set_state(CPL_AUDIO_DRA300);
    LOGI(TAG, "probe: decoder 3 opened, started (WAVE 48 kHz) and closed again: it works");
    return 0;
}
