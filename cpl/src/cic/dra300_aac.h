/* CarPlay's AAC-LC media as access units for the DRA300's own decoder (audio_dra300.c): the
 * queue between the phone and decoder 3, and what to send next. No thread, no lock, no DSP call here: audio_dra300.c
 * calls it under its lock and sends what it returns through dra300_pcm (cfg.aac).
 *
 * What the DSP firmware does with such units (both tested CIC versions, read in its code, not run in a car):
 *   - it keeps up to 16 KB of input and decodes it on its own clock (pull mode), so units are handed over only as far
 *     ahead as DRA_AAC_AHEAD_UNITS: as much time as the PCM path leaves with the DSP;
 *   - a unit it cannot decode makes it build a new decoder and drop everything it holds, and its bit reader does not
 *     look for the end of a unit, so it must not get one: each is checked here (dra_aac_unit_check), and a refused or
 *     lost unit becomes a valid silent one (the sound fades out and in over the overlap), as on the SH4;
 *   - in the first unit after a START, and every 65536 units after that (a 16-bit counter), it looks for an ADTS
 *     header at every byte, which plain coded data can contain by chance: a silent unit of ours goes out there.
 *
 * Drift: compressed units cannot be corrected by single frames. What is queued here and in the DSP together (smoothed)
 * is held at the target by dropping a unit or sending a silent one (21.3 ms at 48 kHz): at a quiet unit as soon as it
 * is most of a unit off, anywhere (then at the shortest of the next few units) only when it is three units off.
 *
 * Where the DSP is: by bytes. Its 0xA7 time info counts the bytes of our units it has consumed (since the START; a
 * FLUSH does not reset it; without our 32-byte pack headers and padding), and its input level in whole packs, headers
 * and padding counted (measured in the car, 2026-12-18 and 2026-12-19): the level is turned back into the units' bytes
 * by the packs of the newest units sent. The bytes sent since the START or FLUSH less those consumed are units it has
 * not decoded yet: in its input, in a buffer it has not taken, or being decoded. Walked back from the newest by their
 * sizes they are time. Its decoded output on top of that is told by its played count (decoded), at most OUT_UNITS: the
 * played count alone is not trusted, as in the car it ran ~430 ms ahead after a FLUSH. Bytes neither consumed nor in
 * its input nor in a buffer with it are input its decoder dropped (it fails: what it held is gone). More in its input
 * than the units sent since the START or FLUSH is input that is not ours, of unknown time: such an answer moves
 * nothing. Input no longer consumed is reported too; for that audio_dra300.c opens the session again.
 *
 * Its start: after a START or FLUSH the car's DSP did not start on our 16 silent priming units (3 s, twice) and started
 * within 0.04 s once the phone's units came. So until it plays, one buffer of silent units goes, then nothing until the
 * queue has primed, then the phone's units as the clock allows. */
#ifndef CIC_DRA300_AAC_H
#define CIC_DRA300_AAC_H

#include <stddef.h>
#include <stdint.h>

#include "dra300_pcm.h"

#define DRA_AAC_SAMPLES 1024u
#define DRA_AAC_SLOTS 64u            /* queued units at most: 1.37 s at 48 kHz */
#define DRA_AAC_AHEAD_UNITS 16u      /* units the DSP holds at most: 341 ms (PCM: 83 ms of input buffer + 168..336) */
#define DRA_AAC_BURST 4u             /* units per DSP buffer: 85 ms */
#define DRA_AAC_QUERY_US 500000u     /* 0xA7 time info this often */
#define DRA_AAC_START_QUERY_US 20000u   /* ... until it is seen to play after a START or flush (at most 3 s) */
#define DRA_AAC_WINDOW_BYTES 4096u   /* sent, not consumed, not in its input or a buffer, normally: what it decodes (the
                                      * car: 0.2..2.3 KB); more is input it dropped */
#define DRA_AAC_OUT_RATE 44100u      /* the rate its played count (decoded) runs at: the mixer's */

/* What a time info did to the position (dra_aac.pos.event): each but KEPT and FOREIGN bases the bytes consumed anew. */
enum dra_aac_pos_event {
    DRA_AAC_POS_KEPT,
    DRA_AAC_POS_LOW,                 /* less not consumed than its input holds: it consumed new units before the base */
    DRA_AAC_POS_BACK,                /* its played count went back without a START or flush: a new decoder, input gone */
    DRA_AAC_POS_DROP,                /* not consumed and not with it: its decoder dropped its input */
    DRA_AAC_POS_EMPTY,               /* playing, its input empty and no buffer with it: nothing it has not consumed */
    DRA_AAC_POS_FOREIGN              /* its input holds more than the units sent since the START or flush: input not
                                      * ours, of unknown time; nothing based anew, the clock goes on */
};

struct dra_aac {
    int rate;
    uint32_t unit_us;
    uint32_t target_us, over_us;
    /* queue; len 0: a lost unit */
    uint8_t (*unit)[DRA300_AAC_UNIT_MAX];
    uint16_t len[DRA_AAC_SLOTS];
    uint32_t r, w;
    int primed;                      /* 0: silent units go out until the queue holds the target */
    int32_t ema_us;                  /* smoothed: queued here and in the DSP together */
    /* the DSP */
    uint32_t since_start;            /* units since its decoder was made */
    uint32_t sent_n;                 /* units since the START or the last flush */
    uint64_t sent_bytes;             /* their bytes since then, as the DSP counts them (no header, no padding) */
    uint16_t sent_size[DRA_AAC_SLOTS];   /* bytes of each */
    uint16_t sent_pad[DRA_AAC_SLOTS];    /* zero bytes sent right after each (to the end of the DSP's range) */
    uint32_t burst_left;             /* units still to go into the buffer being filled */
    int64_t ahead_us;                /* what the DSP had to play at ahead_at */
    uint64_t ahead_at, query_at, flushed_at, progress_at;
    uint32_t cons_base;              /* its consumed count less sent_bytes plus what it has not consumed: its count
                                      * when the START or flush was, moved by each new base */
    int cons_set;                    /* cons_base taken (the first answer after a START or flush) */
    int64_t play_off_us;             /* sent and never played (it dropped it): its played count is behind by that */
    uint32_t last_consumed, last_decoded;
    int playing;                     /* seen to play (or consume) since the START or flush */
    uint32_t answers;                /* time infos since the START */
    int consuming;                   /* it was seen to consume since then */
    /* what the last time info made of the position */
    struct {
        int64_t not_consumed;        /* bytes sent and not consumed, after any new base */
        uint32_t in_us;              /* ... as time */
        int32_t out_us;              /* its decoded output, by its played count (0 .. OUT_UNITS) */
        enum dra_aac_pos_event event;
    } pos;
    /* counters, for the events and the stop summary (audio_dra300.c) */
    unsigned long units, lost, silent, underruns, trims, overflows, quiet_drops, forced_drops, quiet_inserts,
        forced_inserts, sync_guards, dsp_drops;
    uint64_t bytes;
};

/* One valid silent unit, 2 channels, for either rate (6 bytes). */
extern const uint8_t dra_aac_silence[];
extern const size_t dra_aac_silence_len;
/* 1 if au is that unit. */
int dra_aac_is_silence(const uint8_t *au, size_t len);

/* The bytes of au that may go to the DSP (zeros after its end left off), or 0: au is not one whole 2-channel AAC-LC
 * unit. Looks at the length, the first element, the window description and the END element; what lies between is not
 * read, so about one in four units cut short at a random place still passes. */
size_t dra_aac_unit_check(const uint8_t *au, size_t len);
/* 1 if the firmware's ADTS search would find a header in au: 12 one bits at a byte boundary, then any ID and layer 0. */
int dra_aac_false_sync(const uint8_t *au, size_t len);

/* NULL: no memory. target_ms: queued here when the music starts. over_ms: this much more than that and a full DSP, and
 * the oldest are dropped. */
struct dra_aac *dra_aac_new(int target_ms, int over_ms);
void dra_aac_free(struct dra_aac *q);
void dra_aac_set_rate(struct dra_aac *q, int rate);     /* 44100 or 48000; empties the queue */
uint32_t dra_aac_level_us(const struct dra_aac *q);

/* A unit from the phone in its order; au NULL: a lost one. */
void dra_aac_put(struct dra_aac *q, const uint8_t *au, size_t len, uint64_t now_us);
/* The queue is emptied and primes again (a flush, another owner). */
void dra_aac_clear(struct dra_aac *q);

/* The decoder was started; flushed: the DSP was told to drop its input. */
void dra_aac_started(struct dra_aac *q, uint64_t now_us);
void dra_aac_flushed(struct dra_aac *q, uint64_t now_us);
/* 1: ask the DSP for time info before the next burst (every DRA_AAC_QUERY_US; every DRA_AAC_START_QUERY_US until it
 * is seen to play after a START or flush, for at most 3 s). */
int dra_aac_query_due(const struct dra_aac *q, uint64_t now_us);
enum dra_aac_health { DRA_AAC_OK, DRA_AAC_DROPPED, DRA_AAC_STALLED };
/* Its answer. DROPPED: the DSP's decoder threw its input away and goes on with what comes next; STALLED: it has units
 * (in its input, or sent and not in it yet) and has consumed none for 2 s. q->pos says what it made of it. */
enum dra_aac_health dra_aac_time_info(struct dra_aac *q, const struct dra300_pcm_stats *st, uint64_t now_us);
/* us of sound sent since the START or flush. */
uint64_t dra_aac_sent_us(const struct dra_aac *q);
/* us until the next unit may go (0: now), never past the next time info. Until it plays after a START or flush: by the
 * clock, as if it played from then. */
uint64_t dra_aac_wait(const struct dra_aac *q, uint64_t now_us);
/* The next unit, always a valid one, copied to out. Returns its length. */
size_t dra_aac_next(struct dra_aac *q, uint8_t out[DRA300_AAC_UNIT_MAX]);
/* It was taken by dra300_pcm, with pad zero bytes after it (dra300_pcm_write_unit). */
void dra_aac_sent(struct dra_aac *q, size_t len, uint32_t pad, uint64_t now_us);
/* us of sound the DSP still has to play, by its last time info and the clock since. */
uint32_t dra_aac_ahead_us(const struct dra_aac *q, uint64_t now_us);

#endif
