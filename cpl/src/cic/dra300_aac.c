/* AAC-LC access units for the DRA300's own decoder: the queue and what goes out next (dra300_aac.h). */
#include "dra300_aac.h"

#include <stdlib.h>
#include <string.h>

#define QUIET_LEN 24u                /* bytes: a unit this short holds next to no sound (digital silence is 6..10) */
#define FORCE_UNITS 3                /* this far off the target a step is made in the music too */
#define LOOK_UNITS 8u                /* ... at the shortest of this many */
#define LEVEL_SHIFT 6                /* level smoothing: 1/64 per unit, ~1.4 s */
#define OUT_UNITS 7u                 /* the most it holds decoded besides its input: 149 ms (139 ms seen at starts) */
#define LOW_SLACK 64u                /* bytes: less not consumed than its input holds by more than this is a wrong base */
#define DROP_UNITS 8u                /* ... or more units than this (the car: up to ~4, a buffer's) */
#define START_POLL_US 3000000u       /* time info every DRA_AAC_START_QUERY_US for at most this long after a START */
#define NO_PROGRESS_US 2000000u

/* Channel pair, common window, no bands, no tools, END. */
const uint8_t dra_aac_silence[] = {0x21, 0x10, 0x04, 0x60, 0x8c, 0x1c};
const size_t dra_aac_silence_len = sizeof(dra_aac_silence);

int dra_aac_is_silence(const uint8_t *au, size_t len)
{
    return au && len == sizeof(dra_aac_silence) && !memcmp(au, dra_aac_silence, len);
}

size_t dra_aac_unit_check(const uint8_t *au, size_t len)
{
    unsigned id, last;
    if (!au || len > DRA300_AAC_UNIT_MAX)
        return 0;
    while (len && !au[len - 1])      /* left over, the DSP would take zeros for another unit */
        len--;
    if (len < 6)                     /* the shortest: a pair with no bands, END */
        return 0;
    /* its end: the END element (111), then zeros up to the byte */
    last = (unsigned)au[len - 2] << 8 | au[len - 1];
    while (!(last & 1u))
        last >>= 1;
    if ((last & 7u) != 7u)
        return 0;
    /* its start: a channel pair, or data or fill before it (encoders put their name there). A single channel is not
     * stereo, and ADTS starts as an end. */
    id = au[0] >> 5;
    if (id == 4 || id == 6)
        return len;
    if (id != 1)
        return 0;
    if (au[0] & 1u) {                /* common window: its description is the pair's next bits */
        const unsigned info = (unsigned)au[1] << 8 | au[2];
        const int is_short = (info >> 13 & 3u) == 2u;
        const unsigned max_sfb = is_short ? info >> 8 & 15u : info >> 6 & 63u;
        if (info >> 15 || max_sfb > (is_short ? 14u : 49u))
            return 0;                /* the reserved bit; more bands than 44.1 and 48 kHz have */
        if (!is_short && ((info >> 5 & 1u) || (info >> 3 & 3u) == 3u))
            return 0;                /* prediction is not LC; a reserved mid/side value */
    }
    return len;
}

int dra_aac_false_sync(const uint8_t *au, size_t len)
{
    size_t i;
    for (i = 0; i + 1 < len; i++)
        if (au[i] == 0xFF && (au[i + 1] & 0xF6) == 0xF0)
            return 1;
    return 0;
}

struct dra_aac *dra_aac_new(int target_ms, int over_ms)
{
    struct dra_aac *q = calloc(1, sizeof(*q));
    if (!q)
        return NULL;
    q->unit = malloc(sizeof(*q->unit) * DRA_AAC_SLOTS);
    if (!q->unit) {
        free(q);
        return NULL;
    }
    q->target_us = (uint32_t)target_ms * 1000u;
    q->over_us = (uint32_t)over_ms * 1000u;
    dra_aac_set_rate(q, 48000);
    return q;
}

void dra_aac_free(struct dra_aac *q)
{
    if (!q)
        return;
    free(q->unit);
    free(q);
}

void dra_aac_set_rate(struct dra_aac *q, int rate)
{
    q->rate = rate;
    q->unit_us = DRA_AAC_SAMPLES * 1000000u / (uint32_t)rate;
    dra_aac_clear(q);
}

uint32_t dra_aac_level_us(const struct dra_aac *q) { return (q->w - q->r) * q->unit_us; }

/* Drops the oldest until no more than keep_us are queued. */
static void trim_to(struct dra_aac *q, uint32_t keep_us)
{
    while (q->w != q->r && dra_aac_level_us(q) > keep_us)
        q->r++;
    q->trims++;
}

/* Queued here and in the DSP when all is well: the DSP is filled in bursts, so it lacks half of one on average. */
static uint32_t nominal_us(const struct dra_aac *q)
{
    return q->target_us + (DRA_AAC_AHEAD_UNITS - DRA_AAC_BURST / 2u) * q->unit_us;
}

void dra_aac_put(struct dra_aac *q, const uint8_t *au, size_t len, uint64_t now_us)
{
    const uint32_t full = DRA_AAC_AHEAD_UNITS * q->unit_us;
    uint32_t i, ahead, room;
    if (q->w - q->r == DRA_AAC_SLOTS) {
        q->r++;
        q->overflows++;
    }
    i = q->w % DRA_AAC_SLOTS;
    q->len[i] = 0;
    if (au && len && len <= DRA300_AAC_UNIT_MAX) {
        memcpy(q->unit[i], au, len);
        q->len[i] = (uint16_t)len;
    } else {
        q->lost++;
    }
    q->w++;
    q->units++;
    if (!q->primed)
        return;
    /* the middle of the unit, as audio_dra300.c does for a packet */
    ahead = dra_aac_ahead_us(q, now_us);
    q->ema_us += ((int32_t)(dra_aac_level_us(q) + ahead - q->unit_us / 2) - q->ema_us) >> LEVEL_SHIFT;
    room = ahead < full ? full - ahead : 0;   /* after a stall of ours the DSP needs this first */
    if (dra_aac_level_us(q) > q->target_us + room + q->over_us) {
        trim_to(q, q->target_us + room);
        q->ema_us = (int32_t)nominal_us(q);
    }
}

void dra_aac_clear(struct dra_aac *q)
{
    q->r = q->w;
    q->primed = 0;
}

uint32_t dra_aac_ahead_us(const struct dra_aac *q, uint64_t now_us)
{
    int64_t left;
    /* Not seen to play since the START or flush (asked every 20 ms, for at most START_POLL_US): what went is all still
     * with it, so no more than its share goes before it plays. Each buffer of silent units ends its range, so it can play
     * them at once; one that starts late gets no more silence meanwhile, and the phone's units wait in the queue, while
     * it has room for them (then they go by the clock and the drift hold takes the excess back once it plays). */
    if (!q->playing && now_us - q->flushed_at < START_POLL_US && q->w - q->r < DRA_AAC_SLOTS - 2u * DRA_AAC_BURST)
        return q->ahead_us > 0 ? (uint32_t)q->ahead_us : 0;
    left = q->ahead_us - (int64_t)(now_us - q->ahead_at);
    return left > 0 ? (uint32_t)left : 0;
}

uint64_t dra_aac_sent_us(const struct dra_aac *q)
{
    return (uint64_t)q->sent_n * DRA_AAC_SAMPLES * 1000000u / (uint32_t)q->rate;
}

/* A START and a FLUSH set its played count to 0 and leave nothing to play; its consumed count goes on over a FLUSH
 * (measured), so the next answer is its base. */
void dra_aac_flushed(struct dra_aac *q, uint64_t now_us)
{
    q->sent_n = 0;
    q->sent_bytes = 0;
    q->burst_left = 0;
    q->ahead_us = 0;
    q->ahead_at = q->query_at = q->progress_at = q->flushed_at = now_us;
    q->cons_set = 0;
    q->play_off_us = 0;
    q->last_decoded = 0;
    q->playing = 0;
}

void dra_aac_started(struct dra_aac *q, uint64_t now_us)
{
    dra_aac_flushed(q, now_us);
    q->since_start = 0;
    q->primed = 0;
    q->last_consumed = 0;
    q->answers = q->consuming = 0;
}

/* Not yet seen to play since the START or flush (in the car it began 0.17-0.6 s after one, once the phone's units came):
 * asked often, so that its start is seen at once. */
static int polling_fast(const struct dra_aac *q, uint64_t now_us)
{
    return !q->playing && now_us - q->flushed_at < START_POLL_US;
}

int dra_aac_query_due(const struct dra_aac *q, uint64_t now_us)
{
    if (!q->sent_n)                  /* after a START or flush, before the first unit: its consumed count is the base */
        return !q->cons_set && q->query_at == q->flushed_at;   /* asked once: unanswered, the units go anyway */
    return !q->burst_left &&
           now_us - q->query_at >= (polling_fast(q, now_us) ? DRA_AAC_START_QUERY_US : DRA_AAC_QUERY_US);
}

/* us of the newest units sent that bytes of them hold, by their sizes; before the oldest size kept, at the average. */
static uint32_t bytes_us(const struct dra_aac *q, uint64_t bytes)
{
    const uint32_t kept = q->sent_n < DRA_AAC_SLOTS ? q->sent_n : DRA_AAC_SLOTS;
    uint64_t us = 0, seen = 0;
    uint32_t k;
    for (k = 1; k <= kept && bytes; k++) {
        const uint32_t size = q->sent_size[(q->sent_n - k) % DRA_AAC_SLOTS];
        seen += size;
        if (bytes >= size) {
            us += q->unit_us;
            bytes -= size;
        } else {
            us += (uint64_t)q->unit_us * bytes / size;
            bytes = 0;
        }
    }
    if (bytes && seen)
        us += (uint64_t)q->unit_us * bytes * kept / seen;
    return us > 0xffffffffu ? 0xffffffffu : (uint32_t)us;
}

/* Its level is the fill of its input ring: our whole packs, a header and the unit padded to 4 (a silent unit is 40 bytes
 * of it, 6 of them its own), and the zero bytes that ended a range; its consumed count only the units' bytes (read, and
 * measured in the car 2026-12-19: in its pauses the level fell 40 bytes for each 6 consumed). The units' bytes of a
 * level: from the newest byte sent, skip bytes not in the ring yet (not_in_ring), then the packs and zeros of the units
 * before walked back, the oldest maybe in part (its header read); before the oldest size kept, at the bytes per stream
 * byte of those kept. *out: the bytes of the units not in the ring yet; *left: level past the units sent since the START
 * or flush, not ours. */
static uint32_t level_bytes(const struct dra_aac *q, uint32_t level, uint32_t skip, uint32_t *left, uint32_t *out)
{
    const uint32_t kept = q->sent_n < DRA_AAC_SLOTS ? q->sent_n : DRA_AAC_SLOTS;
    uint64_t b = 0, packs = 0;
    uint32_t k;
    *out = 0;
    /* walked from the newest byte sent: skip bytes not in its ring yet, then level bytes in it. A unit with any of its
     * pack not in the ring cannot be read yet: its bytes count as not in it. */
    for (k = 1; k <= kept && (skip || level); k++) {
        const uint32_t i = (q->sent_n - k) % DRA_AAC_SLOTS, size = q->sent_size[i];
        const uint32_t pack = DRA300_PACK_HDR + ((size + 3u) & ~3u);
        uint32_t pad = q->sent_pad[i], n;
        n = pad < skip ? pad : skip;             /* its zeros: no unit bytes */
        pad -= n;
        skip -= n;
        n = pad < level ? pad : level;
        level -= n;
        if (skip) {
            *out += size;
            n = pack < skip ? pack : skip;
            skip -= n;
            n = pack - n < level ? pack - n : level;   /* the part of it in the ring */
            level -= n;
            continue;
        }
        if (level >= pack) {
            b += size;
            packs += pack + q->sent_pad[i];
            level -= pack;
        } else {
            b += level < size ? level : size;
            level = 0;
        }
    }
    if (level && q->sent_n > kept && packs) {   /* sent, but their sizes are no longer kept */
        b += (uint64_t)level * b / packs;
        level = 0;
    }
    *left = level;
    return b > 0xffffffffu ? 0xffffffffu : (uint32_t)b;
}

/* Bytes sent and not in its ring yet: in buffers it has not given back, and in the range it is filling (it takes a range
 * into the ring only when it is full: dra300_pcm.h DRA300_RANGE). */
static uint32_t not_in_ring(const struct dra300_pcm_stats *st)
{
    const uint64_t copied = st->stream_bytes > st->with_dsp_bytes ? st->stream_bytes - st->with_dsp_bytes : 0u;
    return st->with_dsp_bytes + (uint32_t)(copied % DRA300_RANGE);
}

enum dra_aac_health dra_aac_time_info(struct dra_aac *q, const struct dra300_pcm_stats *st, uint64_t now_us)
{
    const int64_t played = (int64_t)((uint64_t)st->dsp_decoded * 1000000u / DRA_AAC_OUT_RATE);
    const int64_t sent_us = (int64_t)dra_aac_sent_us(q);
    const int back = st->dsp_decoded < q->last_decoded;
    uint32_t foreign, buf_bytes;     /* buf_bytes: the units' bytes not in its ring yet */
    const uint32_t level = level_bytes(q, st->dsp_level, not_in_ring(st), &foreign, &buf_bytes);
    int64_t not_consumed, gap, out, to_play;
    uint32_t in_before;
    enum dra_aac_health h = DRA_AAC_OK;
    q->query_at = now_us;
    if (q->answers++ && st->dsp_consumed != q->last_consumed)
        q->consuming = 1;
    /* No progress: units in its input, or sent and not in it yet (a buffer with it, a range not full), and none of them
     * consumed. An empty input with units waiting outside it counts: with no input it decodes nothing, so its count
     * stands as long as they wait, and only this check ends that. */
    if (st->dsp_consumed != q->last_consumed || (!st->dsp_level && !buf_bytes))
        q->progress_at = now_us;
    else if (now_us - q->progress_at >= NO_PROGRESS_US)
        return DRA_AAC_STALLED;
    q->last_consumed = st->dsp_consumed;
    if (!q->cons_set) {
        /* the first answer after the START or flush, asked before the first unit goes (dra_aac_query_due): nothing of
         * ours consumed since. Taken after units had gone, one it had consumed already put the base that unit off, which
         * read through short units behind it as hundreds of ms not in its input: a drop. */
        q->cons_base = st->dsp_consumed;
        q->cons_set = 1;
        if (!q->sent_n) {
            q->last_decoded = st->dsp_decoded;
            return h;
        }
    }
    if (!q->playing && (st->dsp_decoded > q->last_decoded || st->dsp_consumed != q->cons_base))
        q->playing = 1;
    q->last_decoded = st->dsp_decoded;
    not_consumed = (int64_t)q->sent_bytes - (int64_t)(uint32_t)(st->dsp_consumed - q->cons_base);
    in_before = bytes_us(q, (uint64_t)(not_consumed > 0 ? not_consumed : 0));
    gap = not_consumed - level - buf_bytes;
    q->pos.event = DRA_AAC_POS_KEPT;
    if (back) {
        /* its count began again with no START or flush of ours: a new decoder, as after one dropped its input
         * (inferred, not seen) */
        q->pos.event = DRA_AAC_POS_BACK;
        h = DRA_AAC_DROPPED;
    } else if (foreign > LOW_SLACK) {
        /* More in its input than the units sent since the START or flush: what was sent before a FLUSH in a range it had
         * not taken in, when completing that range before the FLUSH failed (dra300_pcm_flush; the car, 2026-12-19: 47
         * silent units right after a FLUSH that sent 4). Units of unknown size and time: the answer moves nothing and
         * the clock goes on. Turned into time at the size of the units sent, 1.9 KB came to 6.7 s there. */
        q->pos.event = DRA_AAC_POS_FOREIGN;
    } else if (not_consumed + LOW_SLACK < (int64_t)level) {
        q->pos.event = DRA_AAC_POS_LOW;
    } else if (q->playing && (gap > (int64_t)DRA_AAC_WINDOW_BYTES ||
                              in_before > bytes_us(q, (uint64_t)level + buf_bytes) + DROP_UNITS * q->unit_us)) {
        /* sent, not consumed, and neither in its input nor with it, more than it decodes at a time: its decoder
         * dropped it and goes on (the car: at its output's off, 2026-12-18) */
        q->pos.event = DRA_AAC_POS_DROP;
        h = DRA_AAC_DROPPED;
    } else if (q->playing && !st->dsp_level && !buf_bytes && in_before > 2u * q->unit_us) {
        q->pos.event = DRA_AAC_POS_EMPTY;
    }
    if (q->pos.event != DRA_AAC_POS_KEPT && q->pos.event != DRA_AAC_POS_FOREIGN) {
        not_consumed = q->pos.event == DRA_AAC_POS_EMPTY ? 0 : (int64_t)level + buf_bytes;
        q->cons_base = st->dsp_consumed - (uint32_t)(q->sent_bytes - (uint64_t)not_consumed);
    }
    if (not_consumed < 0)
        not_consumed = 0;
    q->pos.not_consumed = not_consumed;
    q->pos.in_us = bytes_us(q, (uint64_t)not_consumed);
    /* What it dropped is never played: its played count stays behind by that from here (a new decoder: from 0). */
    if (q->pos.event == DRA_AAC_POS_DROP || q->pos.event == DRA_AAC_POS_EMPTY)
        q->play_off_us += (int64_t)in_before - q->pos.in_us;
    else if (q->pos.event == DRA_AAC_POS_BACK)
        q->play_off_us = sent_us - (int64_t)q->pos.in_us - played;
    /* decoded out of its input and not played yet: what was consumed less what it played, if its count says so */
    out = sent_us - (int64_t)q->pos.in_us - played - q->play_off_us;
    q->pos.out_us = (int32_t)(out <= 0 ? 0 : out >= (int64_t)(OUT_UNITS * q->unit_us) ? (int64_t)(OUT_UNITS * q->unit_us) : out);
    to_play = (int64_t)q->pos.in_us + q->pos.out_us;
    if (to_play < 0)
        to_play = 0;
    if (h == DRA_AAC_DROPPED) {
        q->dsp_drops++;
        q->since_start = 0;          /* a new decoder: it looks for ADTS again */
    }
    if (!q->playing || q->pos.event == DRA_AAC_POS_FOREIGN)
        return h;                    /* the clock paces until it plays, or goes on (dra_aac_sent, dra_aac_wait) */
    q->ahead_us = to_play;
    q->ahead_at = now_us;
    return h;
}

/* What the queue holds before the phone's units go: the target, and what the DSP lacks of its share by the last
 * reckoning (silent units fill it meanwhile), so that the two come to nominal_us(). */
static uint32_t prime_us(const struct dra_aac *q)
{
    const int64_t full = (int64_t)(DRA_AAC_AHEAD_UNITS - DRA_AAC_BURST / 2u) * q->unit_us;   /* as nominal_us() */
    return q->target_us + (q->ahead_us < full ? (uint32_t)(full - (q->ahead_us > 0 ? q->ahead_us : 0)) : 0u);
}

uint64_t dra_aac_wait(const struct dra_aac *q, uint64_t now_us)
{
    const uint32_t ahead = dra_aac_ahead_us(q, now_us), room = (DRA_AAC_AHEAD_UNITS - DRA_AAC_BURST) * q->unit_us;
    uint64_t w = q->burst_left || ahead <= room ? 0 : ahead - room;
    /* No longer than to the next time info, so that a wrong reckoning is checked at once: the phone's units do not wake
     * the writer, and in one wait of seconds they overflow the queue. */
    if (w && q->sent_n) {
        const uint64_t due = q->query_at + (polling_fast(q, now_us) ? DRA_AAC_START_QUERY_US : DRA_AAC_QUERY_US);
        const uint64_t to_query = due > now_us ? due - now_us : 1;
        if (to_query < w)
            w = to_query;
    }
    return w;
}

static size_t silent_unit(struct dra_aac *q, uint8_t *out)
{
    memcpy(out, dra_aac_silence, sizeof(dra_aac_silence));
    q->silent++;
    return sizeof(dra_aac_silence);
}

/* A step here, with the level err_us off: 0 no, 1 the unit is quiet (or lost), 2 forced. */
static int step_here(const struct dra_aac *q, int32_t err_us)
{
    const uint32_t head = q->len[q->r % DRA_AAC_SLOTS];
    uint32_t k;
    if (err_us < (int32_t)(q->unit_us * 3u / 4u))
        return 0;
    if (head <= QUIET_LEN)
        return 1;
    if (err_us < (int32_t)(FORCE_UNITS * q->unit_us))
        return 0;
    for (k = 1; k < LOOK_UNITS && q->r + k != q->w; k++)
        if (q->len[(q->r + k) % DRA_AAC_SLOTS] < head)
            return 0;                /* a shorter one comes within the next few */
    return 2;
}

size_t dra_aac_next(struct dra_aac *q, uint8_t out[DRA300_AAC_UNIT_MAX])
{
    const uint32_t burst = DRA_AAC_BURST * q->unit_us;
    uint32_t level = dra_aac_level_us(q), i;
    int32_t err;
    int step;
    if (!q->since_start)
        return silent_unit(q, out);
    if (!q->primed) {
        const uint32_t prime = prime_us(q);
        if (level < prime || q->w == q->r)
            return silent_unit(q, out);
        if (level > prime + burst + q->unit_us)
            trim_to(q, prime + burst / 2);
        q->primed = 1;
        q->ema_us = (int32_t)nominal_us(q);
    }
    err = q->ema_us - (int32_t)nominal_us(q);
    if (q->w - q->r > 1 && (step = step_here(q, err)) != 0) {
        q->r++;
        q->ema_us -= (int32_t)q->unit_us;
        if (step == 1)
            q->quiet_drops++;
        else
            q->forced_drops++;
    } else if (q->w != q->r && (step = step_here(q, -err)) != 0) {
        q->ema_us += (int32_t)q->unit_us;
        if (step == 1)
            q->quiet_inserts++;
        else
            q->forced_inserts++;
        return silent_unit(q, out);
    }
    if (q->w == q->r) {
        q->primed = 0;
        q->underruns++;
        return silent_unit(q, out);
    }
    i = q->r % DRA_AAC_SLOTS;
    if (!(q->since_start & 0xffffu) && dra_aac_false_sync(q->unit[i], q->len[i])) {
        q->sync_guards++;
        return silent_unit(q, out);
    }
    q->r++;
    if (!q->len[i])
        return silent_unit(q, out);
    memcpy(out, q->unit[i], q->len[i]);
    return q->len[i];
}

void dra_aac_sent(struct dra_aac *q, size_t len, uint32_t pad, uint64_t now_us)
{
    /* Until it plays, the clock paces as if it played from the START or FLUSH, but not over its first 16 units: those
     * are what it starts on, counted as not played until it is seen to play. */
    if (!q->playing && q->sent_n < DRA_AAC_AHEAD_UNITS)
        q->ahead_us = (int64_t)(q->sent_n + 1u) * q->unit_us;
    else
        q->ahead_us = (int64_t)dra_aac_ahead_us(q, now_us) + q->unit_us;
    q->ahead_at = now_us;
    q->sent_size[q->sent_n % DRA_AAC_SLOTS] = (uint16_t)len;
    q->sent_pad[q->sent_n % DRA_AAC_SLOTS] = (uint16_t)pad;
    q->sent_bytes += len;
    q->sent_n++;
    q->since_start++;
    q->bytes += len;
    q->burst_left = (q->burst_left ? q->burst_left : DRA_AAC_BURST) - 1;
}
