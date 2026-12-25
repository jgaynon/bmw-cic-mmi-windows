/* CarPlay voice on the CIC's io-audio devices (voice_qnx.h): AirPlay LPCM
 * or Opus streams -> 16 kHz mono -> FABSDS (Siri, calls, alerts: connection 0x31)
 * or FABNavi (prompts, stream 101: connection 0x58, BMW's navigation voice, which
 * the car mixes over the music), and FACBMIC voice 1 (0-based) -> the phone's microphone
 * uplink. See voice_qnx.h for the io-audio configuration. FABNavi is untested on hardware.
 *
 * Threads:
 *   - AirPlay receive threads call voice_stream_packet: convert + resample, or decode Opus,
 *     outside the lock, then copy into the stream's ring under g_v.lock.
 *   - One playback thread per output mixes its streams' rings and writes its device
 *     while its connection is granted, opens the device after the prebuffer, plays
 *     out and closes it when every stream has gone quiet. It also computes the
 *     output's busy flag (voice_busy, voice_nav_busy).
 *   - The capture thread keeps FACBMIC open while wanted and feeds the
 *     microphone uplink (or silence at the same pace when FACBMIC is not open).
 * Device calls never block for long: both devices run in non-blocking mode
 * behind select() with timeouts, so voice_stop always joins. */
#include "voice_qnx.h"

#include <errno.h>
#include <math.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include "aec.h"
#include "aec_delay.h"
#include "asn_program.h"
#include "cpl_paths.h"
#include "cp_log.h"
#include "opus_codec.h"
#include "pcm_resample.h"

#define TAG "voice"

/* io-audio devices. */
#define VQ_CARD 0
#define VQ_SDS_DEV 1               /* FABSDS: BMW's speech output (Prompter_1 of etc/sss/<lang>/default.cfg) */
#define VQ_NAV_DEV 0               /* FABNavi: BMW's navigation prompts (Prompter_2, "NAVI") */
#define VQ_CAP_DEV 0               /* FACBMIC */
#define PLAY_FRAG_BYTES 1024
#define PLAY_FRAGS_MAX 12
#define CAP_FRAG_BYTES 2048
#define CAP_FRAGS_MAX 8

/* Output timing. */
#define PREBUF_SAMPLES (VQ_RATE * 35 / 100)   /* 0.35 s before the device opens */
#define RING_SAMPLES (VQ_RATE * 8)            /* per stream: 8 s, 256 KB */
#define PKT_FRAMES_MAX 2048                   /* ap_audio.c receives at most 4096 bytes */
#define SILENCE_PEAK 4                        /* |sample| <= this is digital silence */
#define OPUS_SILENCE_PEAK 32                  /* ... decoded from Opus: zeros come out as up to 11 (noise fill) */
#define VQ_CONCEAL_MAX 5                      /* lost Opus packets filled in a row (100 ms); libopus fades them out */
#define VQ_HOLD_MS 1500                       /* silence within this of sound is queued */
/* What waited for its connection (Siri's waiting sound before 0x31) or came in a burst is heard late, and so is all
 * that follows. A stream holding more than LATE_SAMPLES catches up in its pauses: only their first PAUSE_SAMPLES are
 * queued. Sound is never dropped for it. A call has its own limit (CALL_RING_MAX). */
#define LATE_SAMPLES (VQ_RATE / 2)
#define PAUSE_SAMPLES (VQ_RATE / 5)
#define BUSY_HOLD_MS 500                      /* busy held this long after sound on an open
                                                 stream (CPPlugin adds its own 4 s) */
#define INPUT_IDLE_MS 150                     /* no packet queued for this long: phrase over */
#define CLOSE_IDLE_MS 500                     /* played out and idle this long: close the device */
#define STARVE_MS 300                         /* stream open but late this long: prebuffer again */
/* A call (a telephony stream on FABSDS) plays without a break: its silence is queued like its sound, and FABSDS is
 * never let run dry or stopped between phrases. Stopping/restarting (which re-adds the 0.35 s prebuffer) or
 * underrunning shifts the acoustic echo delay abruptly and makes the echo canceller lose lock; keeping playback
 * continuous lets the reference advance sample by sample so the echo stays where the tracker found it.
 * The same while the phone has the microphone open for Siri, once something has played: Siri's silence is not queued,
 * so FABSDS is given silence between the phrases, and each new phrase waits for its prebuffer behind it. */
#define CALL_LOW_MS 64                        /* FABSDS holds less, nothing to write: a fragment of silence */
#define CALL_RING_MAX (VQ_RATE * 15 / 100)    /* FABSDS and the ring holding this beyond the prebuffer (a burst
                                                 after a stall, a faster phone clock): the ring dropped to it */
#define WAIT_MAX_MS 10000                     /* queued audio dropped if the connection never comes */
#define OPEN_RETRY_MS 3000
/* If the device refuses to open even while its connection is held (e.g. FABSDS params refused with NO_CHANNEL),
 * a queued prompt would otherwise keep voice_busy asserted so 0x31 stays up and displaces media audio. After
 * OPEN_TRIES the queue is dropped and, unless the phone has the microphone open (a call or Siri, where 0x31 is
 * needed anyway), nothing is queued for OPEN_GIVEUP_MS: later sounds on that output are lost but do not hold its
 * connection. */
#define HOLD_TRIES 4                          /* attempts to acquire the device before its connection, spaced by HOLD_RETRY_MS */
#define HOLD_RETRY_MS 5000
#define OPEN_TRIES 4
#define OPEN_FAST_MS 300
#define OPEN_GIVEUP_MS 300000

/* Microphone. */
#define MIC_PACKET_MS 20                      /* DiPlay's default without framesPerPacket */
#define MIC_PACKET_BYTES_MAX 2048             /* ap_audio_mic_send's limit */
/* The most LPCM audio one packet carries, so the packet fits one Ethernet frame unfragmented: Apple's receiver caps
 * each uplink packet at kAirTunesMaxPayloadSizeUDP (1440 = 1500 MTU - 40 IPv6 - 8 UDP - 12 RTP) less 24 for the tag
 * and nonce (_AirPlayReceiver_SendAudio), and the phone's own 48 kHz stereo packets are this size. 20 ms is over it
 * only at 48 kHz (1920 bytes mono); a packet there is 708 samples. */
#define MIC_PCM_BYTES_MAX 1416
#define MIC_SILENCE_FRAMES 256                /* 16 ms at 16 kHz, one FACBMIC fragment */
#define CAP_NO_DATA_MS 2000                   /* FACBMIC open but silent this long: reopen */
#define CAP_RETRY_MS 5000
#define MIC_STATS_MS 10000

/* Echo cancelling (aec.h). The reference (what FABSDS plays) and the mic (what FACBMIC captured) each sit on a
 * timeline of 16 kHz slots. The device's queue count anchors a timeline while it settles (TL_SETTLE_SLOTS after an
 * open or an xrun); after that it only counts samples until an xrun. io-audio's queue count is not a stable clock
 * (on B1107-501-1121A it swings widely against a continuous timeline, which would shift the echo under the
 * canceller's filter if trusted continuously). What remains off after locking drifts slowly (about -2 ms/s), and
 * the echo delay tracker (aec_delay.c) follows it so aec_run reads the reference at the right lag. */
#define TL_SETTLE_SLOTS VQ_RATE                /* 1 s */
#define AEC_FRAME_MAX 1024
#ifndef AEC_PREPARE_MS                        /* the host test has its own */
#define AEC_PREPARE_MS 60000                  /* the canceller is prepared this long after the start, which is busy enough,
                                                 unless a call comes first */
#endif
#define AEC_REF_ACTIVE 64                     /* a reference frame with a peak above this has something to cancel */
/* Lead margin placed ahead of the tracked echo bulk delay inside the canceller's filter (the cabin echo path
 * peaks ~27 ms after its bulk delay, with significant tail energy past 64 ms). */
#define ECHO_PRE_SAMPLES (AEC_RATE * 16 / 1000)
#define ECHO_JUMP_SAMPLES (AEC_RATE * 40 / 1000)    /* a move this big is made at once (first lock, a placement) */
#define ECHO_SLEW_SAMPLES 4                          /* smaller ones this many samples per mic block (~16 ms) */
/* Siri does not go through the canceller: that costs about a quarter of the SH4, which a wireless Siri request does not
 * leave free. Siri would hear itself, so while its voice is heard in the car the phone is sent silence instead of the
 * microphone (siri_mute): talking over Siri is not heard, the voice key still interrupts it.
 * The echo's level does not tell it from the user's voice (it can be the louder one), so the time alone decides: from
 * the moment the sound plays until SAID_TAIL after it, as the echo comes up to ~480 ms later and rings on.
 * Only speech counts, sound of SAID_MIN or more with no gap over SAID_GAP: Siri's waiting sound (~0.64 s) plays while the
 * phone listens already, and the user's first words must not be lost to it. The sound is known before its echo comes, so
 * little or nothing of the first SAID_MIN gets through. A call always goes through the canceller. */
#define SAID_MIN (VQ_RATE * 8 / 10)
#define SAID_GAP (VQ_RATE / 2)
#define SAID_TAIL (VQ_RATE * 65 / 100)

struct timeline {
    uint64_t next;                            /* slot after the last block; 0 = none yet */
    uint64_t since;                           /* first slot since the last open or xrun */
    unsigned long xruns, resyncs;
    long err_min, err_max;                    /* the queue's slot minus the timeline's, once locked, since the report */
    unsigned long errs;
};

static void tl_reset(struct timeline *t)
{
    t->next = 0;
}

static void tl_report_reset(struct timeline *t)
{
    t->resyncs = 0;
    t->errs = 0;
    t->err_min = t->err_max = 0;
}

static int tl_locked(const struct timeline *t)
{
    return t->next && t->next - t->since >= (uint64_t)TL_SETTLE_SLOTS;
}

/* Where a block of n samples goes: est is the slot the device's queue gives (known 0: no queue count). */
static uint64_t tl_place(struct timeline *t, uint64_t est, int known, int n, unsigned long xruns)
{
    uint64_t slot = est;
    if (t->next && xruns != t->xruns) {
        t->resyncs++;                         /* an xrun: the device skipped or dropped samples; settle again */
        t->since = known ? est : t->next;
        if (!known)
            slot = t->next;
    } else if (!t->next) {
        t->since = est;
    } else if (tl_locked(t) || !known) {
        if (known) {
            long err = (long)(int64_t)(est - t->next);
            if (!t->errs || err < t->err_min)
                t->err_min = err;
            if (!t->errs || err > t->err_max)
                t->err_max = err;
            t->errs++;
        }
        slot = t->next;
    } else {
        t->since += (uint64_t)((int64_t)est - (int64_t)t->next);   /* settling: the queue places it */
    }
    t->xruns = xruns;
    t->next = slot + (uint64_t)n;
    return slot;
}

static long slots_ms(long s)
{
    return s * 1000 / VQ_RATE;
}

static uint64_t now_us(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (uint64_t)t.tv_sec * 1000000u + (uint64_t)t.tv_nsec / 1000u;
}

static void sleep_ms(int ms)
{
    struct timespec t;
    t.tv_sec = ms / 1000;
    t.tv_nsec = (long)(ms % 1000) * 1000000L;
    nanosleep(&t, NULL);
}

static int16_t sat16(int32_t v)
{
    return (int16_t)(v > 32767 ? 32767 : v < -32768 ? -32768 : v);
}

/* ======================= pure helpers ======================= */

struct vq_resampler {
    struct pcm_resampler *rs;
};

struct vq_resampler *vq_resampler_new(int in_rate, int out_rate)
{
    struct pcm_resampler *rs = pcm_resampler_new(in_rate, out_rate);
    struct vq_resampler *r;
    if (!rs)
        return NULL;
    r = malloc(sizeof(*r));
    if (!r) {
        pcm_resampler_free(rs);
        return NULL;
    }
    r->rs = rs;
    return r;
}

void vq_resampler_free(struct vq_resampler *r)
{
    if (!r)
        return;
    pcm_resampler_free(r->rs);
    free(r);
}

int vq_resampler_max_out(const struct vq_resampler *r, int n)
{
    return r ? pcm_resampler_max_out(r->rs, n) : 0;
}

int vq_resampler_run(struct vq_resampler *r, const int16_t *in, int n, int16_t *out, int cap)
{
    return r ? pcm_resampler_run(r->rs, in, n, out, cap) : 0;
}

int vq_be16_to_mono(const uint8_t *be, size_t len, int channels, int16_t *out)
{
    int frames, f, c;
    if (channels < 1)
        return 0;
    frames = (int)(len / (2u * (unsigned)channels));
    for (f = 0; f < frames; f++) {
        int32_t sum = 0;
        for (c = 0; c < channels; c++) {
            sum += (int16_t)(uint16_t)((be[0] << 8) | be[1]);
            be += 2;
        }
        out[f] = (int16_t)(sum / channels);
    }
    return frames;
}

void vq_mono_to_be16(const int16_t *in, int n, int channels, uint8_t *out)
{
    int i, c;
    for (i = 0; i < n; i++) {
        uint16_t v = (uint16_t)in[i];
        for (c = 0; c < channels; c++) {
            *out++ = (uint8_t)(v >> 8);
            *out++ = (uint8_t)v;
        }
    }
}

void vq_take_voice(const int16_t *interleaved, int frames, int voices, int index, int16_t *out)
{
    int i;
    for (i = 0; i < frames; i++)
        out[i] = interleaved[i * voices + index];
}

int vq_peak(const int16_t *s, int n)
{
    int i, peak = 0;
    for (i = 0; i < n; i++) {
        int v = s[i] < 0 ? -(int)s[i] : s[i];
        if (v > peak)
            peak = v;
    }
    return peak;
}

/* ======================= devices ======================= */

struct vq_dev {
    void *h;                       /* snd_pcm_t * */
    int fd;
    int capture;
    int dev;                       /* io-audio device number on VQ_CARD */
    int frag_bytes;
    unsigned long xruns;
    unsigned long wbytes;          /* playback: bytes written since the last prepare (io-audio's scount counts from there) */
};

/* io-audio's snd_pcm_channel_status_t fields, as frames (16-bit mono on playback). */
struct vq_qstat {
    long count, free, played, frag, sub;   /* count, free, scount, frag (as is), subbuffered */
    long held;                             /* written since the prepare minus scount: what it holds, if scount counts */
};

/* The device's name for the log. */
static const char *dev_name(int capture, int dev)
{
    return capture ? "FACBMIC" : dev == VQ_NAV_DEV ? "FABNavi" : "FABSDS";
}

struct vq_dev_ops {
    /* Opens playback device `dev` (VQ_SDS_DEV, VQ_NAV_DEV) or, with capture, FACBMIC. 0 or -1; fills frag_bytes. */
    int (*open)(struct vq_dev *d, int capture, int dev);
    /* Writes n samples (16 kHz mono). 0, or -1 if the device failed or stalled. */
    int (*write)(struct vq_dev *d, const int16_t *s, int n);
    /* Up to `bytes` of interleaved capture data within timeout_ms: bytes read,
     * 0 for none yet, -1 if the device failed. */
    int (*read)(struct vq_dev *d, int16_t *buf, int bytes, int timeout_ms);
    /* Plays out what the device holds (bounded wait), then closes it. */
    void (*drain_close)(struct vq_dev *d);
    void (*close)(struct vq_dev *d);
    /* Playback: plays out (drain) or drops what the device holds and leaves it open and ready for the next
     * write. Capture: stops it and drops what it holds, leaving it open and prepared as after open (the next
     * read starts it again). 0, or -1. */
    int (*rest)(struct vq_dev *d, int drain);
    /* Frames in the device's queue: playback, written and not played yet; capture, captured and not read yet.
     * -1 if it cannot say. For the echo canceller's reference timeline. */
    int (*queued)(struct vq_dev *d);
    /* Playback: io-audio's full channel status (vq_qstat), 0 or -1; NULL where there is none (host). Used to
     * inspect buffer fill fields on B1107-501-1121A, where FABSDS's `count` can read 0 after writes. */
    int (*qstat)(struct vq_dev *d, struct vq_qstat *q);
};

#ifdef __QNX__

#include <dlfcn.h>
#include <fcntl.h>
#include <process.h>
#include <sys/asoundlib.h>
#include <sys/select.h>
#include <unistd.h>

#include "cpl_paths.h"

/* libasound.so.2 is loaded on first use: if the CIC has none, voice is off
 * and the rest of libcicplay still loads. */
static struct {
    pthread_mutex_t lock;
    int tried, ok;
    void *h;
    int (*open)(snd_pcm_t **, int, int, int);
    int (*close)(snd_pcm_t *);
    int (*file_descriptor)(snd_pcm_t *, int);
    int (*nonblock_mode)(snd_pcm_t *, int);
    int (*params)(snd_pcm_t *, snd_pcm_channel_params_t *);
    int (*setup)(snd_pcm_t *, snd_pcm_channel_setup_t *);
    int (*status)(snd_pcm_t *, snd_pcm_channel_status_t *);
    int (*prepare)(snd_pcm_t *, int);
    int (*drain)(snd_pcm_t *);
    int (*flush)(snd_pcm_t *, int);
    int (*channel_info)(snd_pcm_t *, snd_pcm_channel_info_t *);   /* log only, may be NULL */
    ssize_t (*write)(snd_pcm_t *, const void *, size_t);
    ssize_t (*read)(snd_pcm_t *, void *, size_t);
} A = {.lock = PTHREAD_MUTEX_INITIALIZER};

#define ASYM(field, name)                                                  \
    do {                                                                   \
        A.field = (__typeof__(A.field))dlsym(A.h, name);                   \
        if (!A.field) {                                                    \
            LOGE(TAG, "libasound has no %s: voice is off", name);          \
            goto fail;                                                     \
        }                                                                  \
    } while (0)

static int asound_load(void)
{
    static const char *const paths[] = {"libasound.so.2", "libasound.so", "/lib/libasound.so.2",
                                        "/usr/lib/libasound.so.2", "/proc/boot/libasound.so.2"};
    size_t i;
    int ok;
    pthread_mutex_lock(&A.lock);
    if (A.tried) {
        ok = A.ok;
        pthread_mutex_unlock(&A.lock);
        return ok ? 0 : -1;
    }
    A.tried = 1;
    for (i = 0; i < sizeof(paths) / sizeof(paths[0]) && !A.h; i++)
        A.h = dlopen(paths[i], RTLD_NOW | RTLD_LOCAL);
    if (!A.h) {
        LOGE(TAG, "libasound.so.2 not found (%s): voice is off", dlerror());
        goto fail;
    }
    LOGI(TAG, "libasound loaded as %s", paths[i - 1]);
    ASYM(open, "snd_pcm_open");
    ASYM(close, "snd_pcm_close");
    ASYM(file_descriptor, "snd_pcm_file_descriptor");
    ASYM(nonblock_mode, "snd_pcm_nonblock_mode");
    ASYM(params, "snd_pcm_plugin_params");
    ASYM(setup, "snd_pcm_plugin_setup");
    ASYM(status, "snd_pcm_plugin_status");
    ASYM(prepare, "snd_pcm_plugin_prepare");
    ASYM(drain, "snd_pcm_plugin_playback_drain");
    ASYM(flush, "snd_pcm_plugin_flush");
    ASYM(write, "snd_pcm_plugin_write");
    ASYM(read, "snd_pcm_plugin_read");
    A.channel_info = (__typeof__(A.channel_info))dlsym(A.h, "snd_pcm_channel_info");
    A.ok = 1;
    pthread_mutex_unlock(&A.lock);
    return 0;
fail:
    A.ok = 0;
    pthread_mutex_unlock(&A.lock);
    return -1;
}

static const char *errstr(int rc)
{
    return strerror(rc < 0 ? -rc : rc);
}

static int channel_of(const struct vq_dev *d)
{
    return d->capture ? SND_PCM_CHANNEL_CAPTURE : SND_PCM_CHANNEL_PLAYBACK;
}

static int pcm_status(struct vq_dev *d)
{
    snd_pcm_channel_status_t st;
    memset(&st, 0, sizeof(st));
    st.channel = channel_of(d);
    if (A.status((snd_pcm_t *)d->h, &st) < 0)
        return -1;
    return st.status;
}

/* Log io-audio channel capabilities when a device refuses params (e.g. why_failed 10 = NO_CHANNEL). */
static void log_refused(snd_pcm_t *h, int channel, const char *name)
{
    snd_pcm_channel_info_t in;
    int rc;
    if (!A.channel_info)
        return;
    memset(&in, 0, sizeof(in));
    in.channel = channel;
    rc = A.channel_info(h, &in);
    LOGW(TAG, "%s: channel info rc %d: subdevice %d '%.36s' flags %08x formats %08x rates %08x, %d..%d Hz, %d..%d "
              "voices, fragment %d..%d align %d, buffer %d", name, rc, (int)in.subdevice, (const char *)in.subname,
         (unsigned)in.flags, (unsigned)in.formats, (unsigned)in.rates, (int)in.min_rate, (int)in.max_rate,
         (int)in.min_voices, (int)in.max_voices, (int)in.min_fragment_size, (int)in.max_fragment_size,
         (int)in.fragment_align, (int)in.max_buffer_size);
}

/* Once per session and device, when a playback device is refused (e.g. no free channel under 0x31): probe what
 * other playback devices/rates io-audio accepts and dump open fds with pidin. Only opened and queried, nothing played. */
static volatile int g_diag_done;
static void diag_refused(int play_dev)
{
    static const struct { int rate, voices; } alt[] = {{22050, 1}, {48000, 2}};
    snd_pcm_t *h;
    int dev;
    unsigned i;
    if (g_diag_done & (1 << play_dev))
        return;
    g_diag_done |= 1 << play_dev;
    for (dev = 0; dev < 5; dev++) {       /* starter.cfg: FABNavi, FABSDS, FABSys1, FABSys2, FABDMB */
        char n[32];
        int rc;
        snprintf(n, sizeof(n), "playback device %d", dev);
        rc = A.open(&h, VQ_CARD, dev, SND_PCM_OPEN_PLAYBACK);
        if (rc < 0) {
            LOGW(TAG, "%s: open %d %s", n, rc, errstr(rc));
            continue;
        }
        log_refused(h, SND_PCM_CHANNEL_PLAYBACK, n);
        A.close(h);
    }
    for (i = 0; i < sizeof(alt) / sizeof(alt[0]); i++) {
        snd_pcm_channel_params_t pp;
        int rc = A.open(&h, VQ_CARD, play_dev, SND_PCM_OPEN_PLAYBACK);
        if (rc < 0)
            continue;
        memset(&pp, 0, sizeof(pp));
        pp.mode = SND_PCM_MODE_BLOCK;
        pp.channel = SND_PCM_CHANNEL_PLAYBACK;
        pp.start_mode = SND_PCM_START_DATA;
        pp.stop_mode = SND_PCM_STOP_STOP;
        pp.buf.block.frag_size = PLAY_FRAG_BYTES;
        pp.buf.block.frags_min = 1;
        pp.buf.block.frags_max = PLAY_FRAGS_MAX;
        pp.format.interleave = 1;
        pp.format.rate = alt[i].rate;
        pp.format.voices = alt[i].voices;
        pp.format.format = SND_PCM_SFMT_S16_LE;
        rc = A.params(h, &pp);
        LOGW(TAG, "%s at %d Hz %d ch: %s (%d, why_failed %u)", dev_name(0, play_dev), alt[i].rate,
             alt[i].voices, rc < 0 ? "refused" : "TAKEN", rc, (unsigned)pp.why_failed);
        A.close(h);
    }
    if (access(CPL_LOGS_ON, F_OK) == 0) {
        int pid = spawnl(P_NOWAIT, "/bin/ksh", "ksh", "-c",
                         "on -p 9 pidin ar > " CPL_LOGDIR "/pidin_voice.txt 2>&1; on -p 9 pidin fds >> " CPL_LOGDIR
                         "/pidin_voice.txt 2>&1", NULL);
        LOGI(TAG, "who holds it: pidin list to " CPL_LOGDIR "/pidin_voice.txt (pid %d)", pid);
    }
}

static int qnx_open(struct vq_dev *d, int capture, int play_dev)
{
    snd_pcm_t *h = NULL;
    snd_pcm_channel_params_t pp;
    snd_pcm_channel_setup_t su;
    const char *name = dev_name(capture, play_dev);
    int dev = capture ? VQ_CAP_DEV : play_dev, rc;
    memset(d, 0, sizeof(*d));
    d->fd = -1;
    d->capture = capture;
    d->dev = dev;
    if (asound_load() != 0)
        return -1;
    rc = A.open(&h, VQ_CARD, dev, capture ? SND_PCM_OPEN_CAPTURE : SND_PCM_OPEN_PLAYBACK);
    if (rc < 0) {
        LOGW(TAG, "%s (card %d device %d) did not open: %d %s", name, VQ_CARD, dev, rc,
             errstr(rc));
        return -1;
    }
    d->h = h;
    memset(&pp, 0, sizeof(pp));
    pp.mode = SND_PCM_MODE_BLOCK;
    pp.channel = channel_of(d);
    pp.start_mode = SND_PCM_START_DATA;
    pp.stop_mode = SND_PCM_STOP_STOP;
    pp.buf.block.frag_size = capture ? CAP_FRAG_BYTES : PLAY_FRAG_BYTES;
    pp.buf.block.frags_min = 1;
    pp.buf.block.frags_max = capture ? CAP_FRAGS_MAX : PLAY_FRAGS_MAX;
    pp.format.interleave = 1;
    pp.format.rate = VQ_RATE;
    pp.format.voices = capture ? VQ_CAPTURE_VOICES : 1;
    pp.format.format = SND_PCM_SFMT_S16_LE;
    rc = A.params(h, &pp);
    if (rc < 0) {
        LOGW(TAG, "%s: params refused: %d %s (why_failed %u)", name, rc, errstr(rc),
             (unsigned)pp.why_failed);
        log_refused(h, channel_of(d), name);
        A.close(h);
        d->h = NULL;
        if (!capture)
            diag_refused(play_dev);
        return -1;
    }
    memset(&su, 0, sizeof(su));
    su.channel = channel_of(d);
    rc = A.setup(h, &su);
    if (rc < 0) {
        LOGW(TAG, "%s: setup failed: %d %s", name, rc, errstr(rc));
        goto fail;
    }
    d->frag_bytes = su.buf.block.frag_size;
    LOGI(TAG, "%s open: %d Hz, %d voices, format %d, fragment %d bytes x %d (min %d max %d)",
         name, (int)su.format.rate, (int)su.format.voices, (int)su.format.format,
         (int)su.buf.block.frag_size, (int)su.buf.block.frags, (int)su.buf.block.frags_min,
         (int)su.buf.block.frags_max);
    if (su.format.rate != VQ_RATE || su.format.voices != pp.format.voices)
        LOGW(TAG, "%s: the device runs %d Hz %d voices, not what was asked", name,
             (int)su.format.rate, (int)su.format.voices);
    if (d->frag_bytes <= 0 || d->frag_bytes > 16384)
        d->frag_bytes = capture ? CAP_FRAG_BYTES : PLAY_FRAG_BYTES;
    rc = A.prepare(h, channel_of(d));
    if (rc < 0) {
        LOGW(TAG, "%s: prepare failed: %d %s", name, rc, errstr(rc));
        goto fail;
    }
    A.nonblock_mode(h, 1);
    d->fd = A.file_descriptor(h, channel_of(d));
    return 0;
fail:
    A.close(h);
    d->h = NULL;
    return -1;
}

/* Waits until fd is readable (capture) or writable (playback). 1 ready,
 * 0 timeout. */
static int qnx_wait(struct vq_dev *d, int timeout_ms)
{
    fd_set set;
    struct timeval tv;
    if (d->fd < 0) {
        sleep_ms(timeout_ms < 10 ? timeout_ms : 10);
        return 1;
    }
    FD_ZERO(&set);
    FD_SET(d->fd, &set);
    tv.tv_sec = timeout_ms / 1000;
    tv.tv_usec = (timeout_ms % 1000) * 1000;
    return select(d->fd + 1, d->capture ? &set : NULL, d->capture ? NULL : &set, NULL, &tv) > 0;
}

static int qnx_write(struct vq_dev *d, const int16_t *s, int n)
{
    const uint8_t *p = (const uint8_t *)s;
    size_t left = (size_t)n * 2;
    int waited = 0, prepared = 0;
    while (left > 0) {
        ssize_t w;
        int st;
        errno = 0;
        w = A.write((snd_pcm_t *)d->h, p, left);
        if (w > 0) {
            p += w;
            left -= (size_t)w;
            d->wbytes += (unsigned long)w;
            continue;
        }
        st = pcm_status(d);
        if (st == SND_PCM_STATUS_UNDERRUN || st == SND_PCM_STATUS_READY) {
            /* The device ran dry (or stopped): start it again. */
            d->xruns++;
            if (prepared++ > 2 || A.prepare((snd_pcm_t *)d->h, SND_PCM_CHANNEL_PLAYBACK) < 0) {
                LOGW(TAG, "%s: prepare after underrun failed", dev_name(0, d->dev));
                return -1;
            }
            d->wbytes = 0;
            continue;
        }
        if (w == 0 || errno == EAGAIN || w == -EAGAIN) {
            if (waited >= 1000) {
                LOGW(TAG, "%s takes no data for 1 s (status %d)", dev_name(0, d->dev), st);
                return -1;
            }
            qnx_wait(d, 100);
            waited += 100;
            continue;
        }
        LOGW(TAG, "%s write failed: %d errno %d (status %d)", dev_name(0, d->dev), (int)w, errno, st);
        return -1;
    }
    return 0;
}

static int qnx_read(struct vq_dev *d, int16_t *buf, int bytes, int timeout_ms)
{
    ssize_t n;
    int st;
    qnx_wait(d, timeout_ms);
    /* Read even after a timeout: with START_DATA a read may be what starts
     * the capture. Non-blocking, so it returns at once. */
    errno = 0;
    n = A.read((snd_pcm_t *)d->h, buf, (size_t)bytes);
    if (n > 0)
        return (int)n;
    st = pcm_status(d);
    if (st == SND_PCM_STATUS_OVERRUN || st == SND_PCM_STATUS_READY) {
        d->xruns++;
        if (A.prepare((snd_pcm_t *)d->h, SND_PCM_CHANNEL_CAPTURE) < 0) {
            LOGW(TAG, "FACBMIC: prepare after overrun failed");
            return -1;
        }
        return 0;
    }
    if (n == 0 || errno == EAGAIN || n == -EAGAIN)
        return 0;
    LOGW(TAG, "FACBMIC read failed: %d errno %d (status %d)", (int)n, errno, st);
    return -1;
}

static void qnx_close(struct vq_dev *d)
{
    if (!d->h)
        return;
    A.flush((snd_pcm_t *)d->h, channel_of(d));
    A.close((snd_pcm_t *)d->h);
    d->h = NULL;
    d->fd = -1;
}

static void qnx_drain_close(struct vq_dev *d)
{
    int i;
    if (!d->h)
        return;
    /* Wait (at most 1 s) until the queue is empty, then the drain the recipe
     * asks for, in blocking mode, which then has nothing left to wait for. */
    for (i = 0; i < 50; i++) {
        snd_pcm_channel_status_t st;
        memset(&st, 0, sizeof(st));
        st.channel = SND_PCM_CHANNEL_PLAYBACK;
        if (A.status((snd_pcm_t *)d->h, &st) < 0 || st.status != SND_PCM_STATUS_RUNNING ||
            st.count <= 0)
            break;
        sleep_ms(20);
    }
    if (i < 50) {
        A.nonblock_mode((snd_pcm_t *)d->h, 0);
        A.drain((snd_pcm_t *)d->h);
    }
    A.close((snd_pcm_t *)d->h);
    d->h = NULL;
    d->fd = -1;
}

static int qnx_rest(struct vq_dev *d, int drain)
{
    int i;
    if (!d->h)
        return -1;
    if (d->capture) {
        A.flush((snd_pcm_t *)d->h, SND_PCM_CHANNEL_CAPTURE);
        return A.prepare((snd_pcm_t *)d->h, SND_PCM_CHANNEL_CAPTURE) < 0 ? -1 : 0;
    }
    for (i = 0; drain && i < 50; i++) {
        snd_pcm_channel_status_t st;
        memset(&st, 0, sizeof(st));
        st.channel = SND_PCM_CHANNEL_PLAYBACK;
        if (A.status((snd_pcm_t *)d->h, &st) < 0 || st.status != SND_PCM_STATUS_RUNNING || st.count <= 0)
            break;
        sleep_ms(20);
    }
    if (drain && i < 50) {
        A.nonblock_mode((snd_pcm_t *)d->h, 0);
        A.drain((snd_pcm_t *)d->h);
        A.nonblock_mode((snd_pcm_t *)d->h, 1);
    } else {
        A.flush((snd_pcm_t *)d->h, SND_PCM_CHANNEL_PLAYBACK);
    }
    d->wbytes = 0;
    return A.prepare((snd_pcm_t *)d->h, SND_PCM_CHANNEL_PLAYBACK) < 0 ? -1 : 0;
}

static int qnx_queued(struct vq_dev *d)
{
    snd_pcm_channel_status_t st;
    if (!d->h)
        return -1;
    memset(&st, 0, sizeof(st));
    st.channel = channel_of(d);
    if (A.status((snd_pcm_t *)d->h, &st) < 0 || st.count < 0)
        return -1;
    return st.count / (2 * (d->capture ? VQ_CAPTURE_VOICES : 1));
}

static int qnx_qstat(struct vq_dev *d, struct vq_qstat *q)
{
    snd_pcm_channel_status_t st;
    if (!d->h || d->capture)
        return -1;
    memset(&st, 0, sizeof(st));
    st.channel = SND_PCM_CHANNEL_PLAYBACK;
    if (A.status((snd_pcm_t *)d->h, &st) < 0)
        return -1;
    q->count = st.count / 2;
    q->free = st.free / 2;
    q->played = (long)(st.scount / 2u);
    q->held = (long)(int32_t)(uint32_t)(d->wbytes - st.scount) / 2;
    q->frag = st.frag;
    q->sub = (long)(st.subbuffered / 2u);
    return 0;
}

static const struct vq_dev_ops qnx_ops = {qnx_open, qnx_write, qnx_read, qnx_drain_close,
                                          qnx_close, qnx_rest, qnx_queued, qnx_qstat};
static const struct vq_dev_ops *g_dev_ops = &qnx_ops;

#else /* !__QNX__: no io-audio here */

static int stub_open(struct vq_dev *d, int capture, int dev)
{
    static int said[3];
    memset(d, 0, sizeof(*d));
    d->capture = capture;
    d->dev = dev;
    if (!said[capture ? 2 : dev == VQ_NAV_DEV]++)
        LOGW(TAG, "%s: io-audio exists only on the CIC (host build)", dev_name(capture, dev));
    return -1;
}
static int stub_write(struct vq_dev *d, const int16_t *s, int n)
{
    (void)d; (void)s; (void)n;
    return -1;
}
static int stub_read(struct vq_dev *d, int16_t *buf, int bytes, int timeout_ms)
{
    (void)d; (void)buf; (void)bytes; (void)timeout_ms;
    return -1;
}
static void stub_close(struct vq_dev *d) { (void)d; }

static int stub_rest(struct vq_dev *d, int drain) { (void)d; (void)drain; return -1; }
static int stub_queued(struct vq_dev *d) { (void)d; return -1; }

static const struct vq_dev_ops stub_ops = {stub_open, stub_write, stub_read, stub_close,
                                           stub_close, stub_rest, stub_queued, NULL};
static const struct vq_dev_ops *g_dev_ops = &stub_ops;

#endif /* __QNX__ */

/* ======================= streams and state ======================= */

struct voice_stream {
    struct voice_stream *next;
    char label[40];
    int telephony;
    int channels;
    int closed;
    struct cp_opus_decoder *opus;  /* NULL: LPCM. Receive thread only, as rs */
    struct vq_resampler *rs;       /* LPCM */
    int16_t *mono, *conv;          /* receive thread scratch; mono: LPCM */
    int conv_cap;
    int16_t *ring;                 /* RING_SAMPLES, g_v.lock */
    unsigned head, count;
    unsigned quiet;                /* samples of silence since the last sound */
    uint64_t last_sound_us, last_enq_us;
    int heard;
    unsigned long packets, silent, overflow, played, expired;
    unsigned long bad, lost, concealed;   /* Opus packets not decoded; packets lost, filled */
    unsigned long given_up;        /* samples dropped because the output's device does not open */
    int out;                       /* VQ_OUT_SDS or VQ_OUT_NAV; g_v.lock */
    int prompt;                    /* stream 101: FABNavi, or FABSDS while the phone's microphone is open (prompt_out) */
};

/* The two outputs. FABSDS under connection 0x31 (eSRC_SDS: the car mutes the music for it) takes Siri, calls and
 * alerts; FABNavi under connection 0x58 (eSRC_NAV_AUTO, its own DSP sink: the car mixes it over the music and turns the
 * music down) takes the prompts (stream 101), keeping them separate from decoder 3's music buffer. */
enum { VQ_OUT_SDS = 0, VQ_OUT_NAV = 1, VQ_OUTS = 2 };
struct vq_out {
    int index, dev;
    const char *name, *conn_name;
    pthread_t tid;
    volatile int conn;             /* its connection granted */
    volatile int busy;             /* computed by its playback thread */
    uint64_t unavail_until;        /* g_v.lock: its device given up until then (now_us), 0 = not */
    int per_prompt;                /* set by voice_start: opened for a phrase and closed after it, never held */
};

static struct {
    pthread_mutex_t lock;          /* streams and their rings, mic parameters, wake_seq/waiters */
    pthread_cond_t cond;           /* wakes idle play_main / cap_main threads (CLOCK_MONOTONIC) */
    pthread_once_t cond_once;
    unsigned wake_seq;
    int waiters;
    struct voice_stream *streams;
    int started;
    volatile int run;
    pthread_t cap_tid;
    struct vq_out out[VQ_OUTS];
    volatile int capture_want;
    volatile int mic_open;
    volatile int sds_playing;      /* 1 while FABSDS playback thread has the device actively playing */
    volatile int hsct_mic_listed;  /* 0x2e in HSCT: -1 unknown, 0 absent, 1 listed (logging only) */
    volatile int hsct_mic_state;   /* 0x2e state when listed, else -1 */
    volatile int hsct_mic_ever;    /* 1 if 0x2e was seen listed at any point during this 0x31 episode */
    volatile int hsct_bt;          /* BMW phone BT connection in HSCT: -1 unknown, 0 absent, 1 listed */
    volatile unsigned hsct_gen;    /* incremented when 0x2e or phone_bt changes */
    int asn;                       /* set by voice_start: 1 if CicHighAsn* is present */
    int mic_gen, mic_codec, mic_rate, mic_channels, mic_telephony;
    voice_mic_sink mic_sink;
} g_v = {.lock = PTHREAD_MUTEX_INITIALIZER,
         .cond_once = PTHREAD_ONCE_INIT,
         .hsct_mic_listed = -1,
         .hsct_mic_state = -1,
         .hsct_bt = -1,
         .out = {{VQ_OUT_SDS, VQ_SDS_DEV, "FABSDS", "0x31"}, {VQ_OUT_NAV, VQ_NAV_DEV, "FABNavi", "0x58"}}};

static void voice_cond_init(void)
{
    pthread_condattr_t ca;
    pthread_condattr_init(&ca);
    pthread_condattr_setclock(&ca, CLOCK_MONOTONIC);
    pthread_cond_init(&g_v.cond, &ca);
    pthread_condattr_destroy(&ca);
}

/* g_v.lock held. Signals only when at least one voice thread is parked in voice_wait_until(). */
static void voice_wake_locked(void)
{
    g_v.wake_seq++;
    if (g_v.waiters > 0)
        pthread_cond_broadcast(&g_v.cond);
}

/* Parks until g_v.wake_seq changes from seq, g_v.run clears, or deadline_us (CLOCK_MONOTONIC; 0 = no limit). */
static void voice_wait_until(unsigned seq, uint64_t deadline_us)
{
    pthread_once(&g_v.cond_once, voice_cond_init);
    pthread_mutex_lock(&g_v.lock);
    if (g_v.run && g_v.wake_seq == seq) {
        g_v.waiters++;
        if (deadline_us == 0) {
            pthread_cond_wait(&g_v.cond, &g_v.lock);
        } else {
            struct timespec ts;
            ts.tv_sec = (time_t)(deadline_us / 1000000u);
            ts.tv_nsec = (long)(deadline_us % 1000000u) * 1000L;
            pthread_cond_timedwait(&g_v.cond, &g_v.lock, &ts);
        }
        g_v.waiters--;
    }
    pthread_mutex_unlock(&g_v.lock);
}

static void stream_free(struct voice_stream *s)
{
    cp_opus_decoder_close(s->opus);
    vq_resampler_free(s->rs);
    free(s->mono);
    free(s->conv);
    free(s->ring);
    free(s);
}

/* g_v.lock held. Drops the oldest samples when full. */
static void ring_put(struct voice_stream *s, const int16_t *in, unsigned n)
{
    unsigned tail, first;
    if (n > RING_SAMPLES) {
        s->overflow += n - RING_SAMPLES;
        in += n - RING_SAMPLES;
        n = RING_SAMPLES;
    }
    if (s->count + n > RING_SAMPLES) {
        unsigned drop = s->count + n - RING_SAMPLES;
        s->head = (s->head + drop) % RING_SAMPLES;
        s->count -= drop;
        s->overflow += drop;
    }
    tail = (s->head + s->count) % RING_SAMPLES;
    first = RING_SAMPLES - tail < n ? RING_SAMPLES - tail : n;
    memcpy(s->ring + tail, in, sizeof(int16_t) * first);
    memcpy(s->ring, in + first, sizeof(int16_t) * (n - first));
    s->count += n;
}

/* g_v.lock held. */
static void ring_drop(struct voice_stream *s, unsigned n)
{
    if (n > s->count)
        n = s->count;
    s->head = (s->head + n) % RING_SAMPLES;
    s->count -= n;
}

/* g_v.lock held. Adds up to n samples of s to acc; returns how many. */
static unsigned ring_mix(struct voice_stream *s, int32_t *acc, unsigned n)
{
    unsigned m = s->count < n ? s->count : n, i;
    for (i = 0; i < m; i++)
        acc[i] += s->ring[(s->head + i) % RING_SAMPLES];
    ring_drop(s, m);
    s->played += m;
    return m;
}

struct voice_stream *voice_stream_open(int type, const char *audio_type, int codec, int rate,
                                       int channels)
{
    struct voice_stream *s;
    char label[40];
    snprintf(label, sizeof(label), "stream %d %s", type, audio_type ? audio_type : "?");
    if (!g_v.started) {
        LOGW(TAG, "%s: voice output not started, dropped", label);
        return NULL;
    }
    if (codec != VOICE_LPCM && codec != VOICE_OPUS) {
        LOGW(TAG, "%s: neither LPCM nor Opus, dropped (no decoder for the voice output)", label);
        return NULL;
    }
    if (channels < 1 || channels > 8) {
        LOGW(TAG, "%s: %d channels, dropped", label, channels);
        return NULL;
    }
    s = calloc(1, sizeof(*s));
    if (!s)
        return NULL;
    snprintf(s->label, sizeof(s->label), "%s", label);
    s->prompt = type == 101;
    s->out = s->prompt && !g_v.mic_open ? VQ_OUT_NAV : VQ_OUT_SDS;
    s->telephony = audio_type && strcmp(audio_type, "telephony") == 0;
    s->channels = channels;
    if (codec == VOICE_OPUS) {
        s->opus = cp_opus_decoder_open();
        s->conv_cap = s->opus ? CP_OPUS_MAX_FRAMES : 0;
    } else {
        s->rs = vq_resampler_new(rate, VQ_RATE);
        s->mono = malloc(sizeof(int16_t) * PKT_FRAMES_MAX);
        s->conv_cap = s->mono ? vq_resampler_max_out(s->rs, PKT_FRAMES_MAX) : 0;
    }
    s->conv = s->conv_cap > 0 ? malloc(sizeof(int16_t) * (size_t)s->conv_cap) : NULL;
    s->ring = malloc(sizeof(int16_t) * RING_SAMPLES);
    if (!s->conv || !s->ring) {
        LOGE(TAG, "%s: %d Hz %d ch not taken (resampler, decoder or memory)", label, rate, channels);
        stream_free(s);
        return NULL;
    }
    pthread_mutex_lock(&g_v.lock);
    s->next = g_v.streams;
    g_v.streams = s;
    voice_wake_locked();
    pthread_mutex_unlock(&g_v.lock);
    LOGI(TAG, "%s: %s %d Hz %d ch -> %s under %s (16 kHz mono%s)", label, s->opus ? "Opus" : "LPCM", rate, channels,
         g_v.out[s->out].name, g_v.out[s->out].conn_name, s->telephony ? ", telephony: latency first" : "");
    return s;
}

/* n samples at 16 kHz in s->conv: queued for the stream's output. */
/* g_v.lock held. A prompt plays on FABSDS under 0x31 while the phone has the microphone open (a call, Siri): that output
 * is the echo canceller's reference (aec_ref_put in play_main), FABNavi is not, and 0x31 is up anyway. Otherwise on
 * FABNavi under 0x58. It moves only with nothing of it queued, so a phrase is not split. 1 if it moved. */
static int prompt_out(struct voice_stream *s)
{
    int want = g_v.mic_open ? VQ_OUT_SDS : VQ_OUT_NAV;
    if (!s->prompt || s->count || s->out == want)
        return 0;
    s->out = want;
    s->last_sound_us = 0;              /* its old output's busy hold ends */
    return 1;
}

static void stream_pcm(struct voice_stream *s, int n)
{
    struct vq_out *o;
    int loud, first = 0, peak, moved;
    uint64_t now;
    peak = vq_peak(s->conv, n);
    loud = peak > (s->opus ? OPUS_SILENCE_PEAK : SILENCE_PEAK);
    now = now_us();
    pthread_mutex_lock(&g_v.lock);
    moved = prompt_out(s);
    o = &g_v.out[s->out];
    if (o->unavail_until && now < o->unavail_until && !(s->out == VQ_OUT_SDS && g_v.mic_open)) {
        s->given_up += (unsigned long)n;   /* no sound counted either: an open stream would hold voice_busy */
        pthread_mutex_unlock(&g_v.lock);
        if (moved)
            LOGI(TAG, "%s: now on %s under %s (given up there for now)", s->label, o->name, o->conn_name);
        return;
    }
    if (loud) {
        s->quiet = 0;
        s->last_sound_us = now;
        if (!s->heard) {
            s->heard = 1;
            first = 1;
        }
    }
    if (loud || s->telephony || (s->last_sound_us && now - s->last_sound_us < VQ_HOLD_MS * 1000u)) {
        if (loud || s->telephony || s->count <= LATE_SAMPLES || s->quiet < PAUSE_SAMPLES)
            ring_put(s, s->conv, (unsigned)n);   /* else a pause left out to catch up (LATE_SAMPLES) */
        if (!loud && s->quiet < PAUSE_SAMPLES)
            s->quiet += (unsigned)n;
        s->last_enq_us = now;
        voice_wake_locked();
    } else {
        s->silent++;
    }
    pthread_mutex_unlock(&g_v.lock);
    if (moved)
        LOGI(TAG, "%s: now on %s under %s (the microphone is %s)", s->label, o->name, o->conn_name,
             s->out == VQ_OUT_SDS ? "open: the echo canceller hears it there" : "closed");
    if (first)
        LOGI(TAG, "%s: first sound (packet %lu, peak %d)", s->label, s->packets, peak);
}

void voice_stream_packet(struct voice_stream *s, const uint8_t *data, size_t len)
{
    int frames, n;
    if (!s || !data)
        return;
    s->packets++;
    if (s->opus) {
        n = cp_opus_decode(s->opus, data, len, s->conv, s->conv_cap);
        if (n <= 0 && s->bad++ == 0)
            LOGW(TAG, "%s: packet %lu (%zu bytes) is not Opus, dropped", s->label, s->packets, len);
    } else {
        if (len > (size_t)PKT_FRAMES_MAX * 2u * (unsigned)s->channels)
            len = (size_t)PKT_FRAMES_MAX * 2u * (unsigned)s->channels;
        frames = vq_be16_to_mono(data, len, s->channels, s->mono);
        n = frames > 0 ? vq_resampler_run(s->rs, s->mono, frames, s->conv, s->conv_cap) : 0;
    }
    if (n > 0)
        stream_pcm(s, n);
}

void voice_stream_lost(struct voice_stream *s, unsigned count)
{
    unsigned i;
    if (!s)
        return;
    s->lost += count;
    for (i = 0; s->opus && i < count && i < VQ_CONCEAL_MAX; i++) {
        int n = cp_opus_conceal(s->opus, s->conv, s->conv_cap);
        if (n <= 0)
            break;
        s->concealed++;
        stream_pcm(s, n);
    }
}

void voice_stream_close(struct voice_stream *s)
{
    unsigned queued;
    if (!s)
        return;
    pthread_mutex_lock(&g_v.lock);
    s->closed = 1;
    queued = s->count;
    voice_wake_locked();
    pthread_mutex_unlock(&g_v.lock);
    LOGI(TAG, "%s closed: %lu packets, %lu silent ones dropped, %u ms still queued (plays out)", s->label, s->packets,
         s->silent, queued * 1000u / VQ_RATE);
    if (s->lost || s->bad)
        LOGI(TAG, "%s: %lu packets lost (%lu filled in), %lu not decoded", s->label, s->lost, s->concealed, s->bad);
}

void voice_connection(int on)
{
    pthread_mutex_lock(&g_v.lock);
    g_v.out[VQ_OUT_SDS].conn = on != 0;
    voice_wake_locked();
    pthread_mutex_unlock(&g_v.lock);
}

void voice_hsct_mic(int mic_listed, int mic_state, int phone_bt)
{
    int fresh = !g_v.out[VQ_OUT_SDS].conn;
    int changed = fresh ||
                  (mic_listed != g_v.hsct_mic_listed) ||
                  (mic_state != g_v.hsct_mic_state) ||
                  (phone_bt != g_v.hsct_bt);
    g_v.hsct_mic_listed = mic_listed;
    g_v.hsct_mic_state = mic_state;
    if (fresh)
        g_v.hsct_mic_ever = (mic_listed == 1);
    else if (mic_listed == 1)
        g_v.hsct_mic_ever = 1;
    g_v.hsct_bt = phone_bt;
    if (changed)
        g_v.hsct_gen++;
}

int voice_busy(void)
{
    return g_v.started && (g_v.mic_open || g_v.out[VQ_OUT_SDS].busy);
}

void voice_nav_connection(int on)
{
    pthread_mutex_lock(&g_v.lock);
    g_v.out[VQ_OUT_NAV].conn = on != 0;
    voice_wake_locked();
    pthread_mutex_unlock(&g_v.lock);
}

int voice_nav_busy(void)
{
    return g_v.started && g_v.out[VQ_OUT_NAV].busy;
}

void voice_capture_want(int on)
{
    pthread_mutex_lock(&g_v.lock);
    g_v.capture_want = on != 0;
    voice_wake_locked();
    pthread_mutex_unlock(&g_v.lock);
}

static const char *codec_str(int codec)
{
    return codec == VOICE_OPUS ? "Opus" : "LPCM";
}

void voice_mic_open(int codec, int rate, int channels, int telephony, voice_mic_sink sink)
{
    pthread_mutex_lock(&g_v.lock);
    g_v.mic_gen++;
    g_v.mic_telephony = telephony;
    g_v.mic_codec = codec;
    g_v.mic_rate = rate;
    g_v.mic_channels = channels;
    g_v.mic_sink = sink;
    g_v.mic_open = 1;
    voice_wake_locked();
    pthread_mutex_unlock(&g_v.lock);
    LOGI(TAG, "microphone opened by the phone: %s %d Hz %d ch%s", codec_str(codec), rate, channels,
         telephony ? " (a call)" : "");
}

void voice_mic_close(void)
{
    pthread_mutex_lock(&g_v.lock);
    g_v.mic_open = 0;
    voice_wake_locked();
    pthread_mutex_unlock(&g_v.lock);
    LOGI(TAG, "microphone closed by the phone");
}

/* ======================= playback thread ======================= */

struct survey {
    unsigned avail;                /* the fullest ring */
    int idle;                      /* no open stream queued anything lately */
    int busy;
    int call;                      /* an open telephony stream (see CALL_LOW_MS) */
};

/* g_v.lock held. Also unlinks closed, played-out streams into *dead and drops
 * audio that waited too long for the connection. */
static void survey_locked(const struct vq_out *o, uint64_t now, int conn, struct survey *sv,
                          struct voice_stream **dead)
{
    struct voice_stream **pp = &g_v.streams;
    memset(sv, 0, sizeof(*sv));
    sv->idle = 1;
    while (*pp) {
        struct voice_stream *s = *pp;
        if (s->out != o->index) {
            pp = &s->next;
            continue;
        }
        if (!conn && s->count && now > s->last_enq_us && now - s->last_enq_us > WAIT_MAX_MS * 1000u) {
            s->expired += s->count;
            ring_drop(s, s->count);
        }
        if (s->closed && s->count == 0) {
            *pp = s->next;
            s->next = *dead;
            *dead = s;
            continue;
        }
        if (s->count > sv->avail)
            sv->avail = s->count;
        if (!s->closed && s->last_enq_us &&
            (now <= s->last_enq_us || now - s->last_enq_us < INPUT_IDLE_MS * 1000u))
            sv->idle = 0;
        if (!s->closed && s->telephony)
            sv->call = 1;
        if (s->count ||
            (!s->closed && s->last_sound_us &&
             (now <= s->last_sound_us || now - s->last_sound_us < BUSY_HOLD_MS * 1000u)))
            sv->busy = 1;
        pp = &s->next;
    }
}

static void reap(struct voice_stream *dead)
{
    while (dead) {
        struct voice_stream *s = dead;
        dead = s->next;
        LOGI(TAG, "%s played out: %lu ms played, %lu ms dropped as overflow, %lu ms expired",
             s->label, s->played * 1000ul / VQ_RATE, s->overflow * 1000ul / VQ_RATE,
             s->expired * 1000ul / VQ_RATE);
        if (s->given_up)
            LOGW(TAG, "%s: %lu ms not heard: %s could not be opened", s->label, s->given_up * 1000ul / VQ_RATE,
                 g_v.out[s->out].name);
        stream_free(s);
    }
}

/* g_v.lock held: the output's device does not open. Everything queued for it goes, and no stream of it counts as
 * sounding, so its busy flag falls and CPPlugin releases its connection (0x31: and takes the media connection back). */
static unsigned give_up_locked(struct vq_out *o, uint64_t now)
{
    struct voice_stream *s;
    unsigned lost = 0;
    for (s = g_v.streams; s; s = s->next) {
        if (s->out != o->index)
            continue;
        lost += s->count;
        s->given_up += s->count;
        ring_drop(s, s->count);
        s->last_sound_us = 0;
    }
    o->unavail_until = now + OPEN_GIVEUP_MS * 1000ull;
    return lost;
}

/* A call's 10 s line: the range of io-audio's status fields after each write, and of the ring before it (frames;
 * frag as is). Which of them follows what FABSDS holds is what it is for. */
enum { QR_COUNT, QR_FREE, QR_HELD, QR_SUB, QR_FRAG, QR_RING, QR_N };
struct qrange {
    long lo[QR_N], hi[QR_N];
    int n;                         /* writes with a status */
    long played0, played1;         /* scount at the first and last of them */
    uint64_t at0, at1;
    unsigned long xruns0;
};

static void qr_add(struct qrange *r, const struct vq_qstat *q, long ring, uint64_t now, unsigned long xruns)
{
    long v[QR_N];
    int i;
    v[QR_COUNT] = q->count, v[QR_FREE] = q->free, v[QR_HELD] = q->held, v[QR_SUB] = q->sub, v[QR_FRAG] = q->frag;
    v[QR_RING] = ring;
    for (i = 0; i < QR_N; i++) {
        if (!r->n || v[i] < r->lo[i])
            r->lo[i] = v[i];
        if (!r->n || v[i] > r->hi[i])
            r->hi[i] = v[i];
    }
    if (!r->n || xruns != r->xruns0) {
        r->played0 = q->played;   /* a prepare restarts scount: the rate is taken from there */
        r->at0 = now;
        r->xruns0 = xruns;
    }
    r->played1 = q->played;
    r->at1 = now;
    r->n++;
}

static void qr_text(const struct qrange *r, char *buf, int cap)
{
#define QR_MS(k) (r->lo[k] * 1000 / VQ_RATE), (r->hi[k] * 1000 / VQ_RATE)
    if (!r->n) {
        snprintf(buf, (size_t)cap, "io-audio's status: none");
        return;
    }
    snprintf(buf, (size_t)cap, "io-audio after a write: count %ld..%ld ms, free %ld..%ld ms, written minus scount "
             "%ld..%ld ms, subbuffered %ld..%ld ms, frag %ld..%ld; scount +%ld ms in %lu ms; the ring before a write "
             "%ld..%ld ms", QR_MS(QR_COUNT), QR_MS(QR_FREE), QR_MS(QR_HELD), QR_MS(QR_SUB), r->lo[QR_FRAG],
             r->hi[QR_FRAG], (r->played1 - r->played0) * 1000 / VQ_RATE, (unsigned long)((r->at1 - r->at0) / 1000u),
             QR_MS(QR_RING));
#undef QR_MS
}

/* Siri's speech on FABSDS (SAID_MIN), on the slot timeline (aec.h): written by its playback thread, read by the capture
 * thread. */
static struct {
    pthread_mutex_t lock;
    uint64_t run, end;             /* the sound being written: its start, and the end of the last of it; 0 = none */
    uint64_t from, to;             /* the last sound long enough to be speech; to = 0: none */
} g_said = {.lock = PTHREAD_MUTEX_INITIALIZER};

/* n samples that play from slot on. */
static void said_put(uint64_t slot, const int16_t *s, int n)
{
    if (vq_peak(s, n) <= AEC_REF_ACTIVE)
        return;
    pthread_mutex_lock(&g_said.lock);
    if (!g_said.end || slot > g_said.end + SAID_GAP)
        g_said.run = slot;
    g_said.end = slot + (uint64_t)n;
    if (g_said.end >= g_said.run + SAID_MIN) {
        g_said.from = g_said.run;
        g_said.to = g_said.end;
    }
    pthread_mutex_unlock(&g_said.lock);
}

/* 1 if the microphone can have heard Siri's speech in the n samples captured from slot on. */
static int said_heard(uint64_t slot, int n)
{
    int heard;
    pthread_mutex_lock(&g_said.lock);
    heard = g_said.to && slot + (uint64_t)n > g_said.from && slot < g_said.to + SAID_TAIL;
    pthread_mutex_unlock(&g_said.lock);
    return heard;
}

static void said_reset(void)
{
    pthread_mutex_lock(&g_said.lock);
    g_said.run = g_said.end = g_said.from = g_said.to = 0;
    pthread_mutex_unlock(&g_said.lock);
}

static void *play_main(void *arg)
{
    struct vq_dev dev;
    int open = 0, need_prebuf = 1, frag_n = PLAY_FRAG_BYTES / 2;
    uint64_t retry_at = 0, starved_since = 0, empty_since = 0, opened_at = 0;
    unsigned long frags = 0, starves = 0;
    unsigned long fills = 0, trimmed = 0;   /* a call: fragments of silence written, samples dropped (CALL_LOW_MS) */
    uint64_t wrote_at = 0;
    int gap = 0;                   /* Siri's microphone open: silence is being written between two phrases */
    /* a call's 10 s line: since call_at, fills and xruns then, FABSDS's queue after each write (samples) */
    uint64_t call_at = 0;
    unsigned long call_fills = 0, call_xruns = 0, call_trimmed = 0;
    int call_qmin = 0, call_qmax = 0;
    struct qrange call_qr;
    int fails = 0;                 /* failed opens in a row */
    /* FABSDS allows only one client at a time (first come, first served), so like FACBMIC it is opened once
     * CarPlay is shown and kept until the session ends; "open" below = a phrase is being played.
     * FABNavi uses the same driver for BMW's navigation prompts and is held the same way (while held, BMW's own
     * navigation voice is not heard), except where o->per_prompt: opened for a prompt, closed when it has played out. */
    struct vq_out *o = arg;
    int sds = o->index == VQ_OUT_SDS;   /* the echo canceller's reference and the microphone's rules: FABSDS only */
    int held = 0, hold_tries = 0, keep;
    uint64_t hold_at = 0;
    struct timeline ref_tl;        /* the echo canceller's reference: where each fragment written plays */
    int16_t *frag = malloc(sizeof(int16_t) * 8192);
    int32_t *acc = malloc(sizeof(int32_t) * 8192);
    memset(&dev, 0, sizeof(dev));
    memset(&ref_tl, 0, sizeof(ref_tl));
    memset(&call_qr, 0, sizeof(call_qr));
    if (!frag || !acc) {
        LOGE(TAG, "%s playback thread: no memory", o->name);
        free(frag);
        free(acc);
        return NULL;
    }
    while (g_v.run) {
        struct voice_stream *dead = NULL, *s;
        struct survey sv;
        uint64_t now = now_us();
        unsigned seq;
        int conn = o->conn, fill, siri;
        pthread_mutex_lock(&g_v.lock);
        seq = g_v.wake_seq;
        survey_locked(o, now, conn, &sv, &dead);
        pthread_mutex_unlock(&g_v.lock);
        reap(dead);
        o->busy = sv.busy || open;
        if (sds)
            g_v.sds_playing = open;
        siri = sds && g_v.mic_open && !sv.call;
        keep = g_v.capture_want && !o->per_prompt;   /* held between phrases while CarPlay is shown */

        if (!open) {
            if (!g_v.capture_want)
                hold_tries = 0, hold_at = 0;
            if (held && !keep) {
                g_dev_ops->close(&dev);
                held = 0;
                LOGI(TAG, "%s given back (session over)", o->name);
            } else if (!held && keep && hold_tries < HOLD_TRIES && now >= hold_at && !conn) {
                hold_tries++;
                hold_at = now + HOLD_RETRY_MS * 1000ull;
                if (g_dev_ops->open(&dev, 0, o->dev) == 0) {
                    held = 1;
                    LOGI(TAG, "%s open and kept open while CarPlay is shown (try %d)", o->name, hold_tries);
                }
            }
            if (conn && sv.avail > 0 && (sv.avail >= PREBUF_SAMPLES || sv.idle) &&
                now >= retry_at) {
                if (held || g_dev_ops->open(&dev, 0, o->dev) == 0) {
                    open = 1;
                    held = 0;
                    fails = 0;
                    pthread_mutex_lock(&g_v.lock);
                    o->unavail_until = 0;
                    pthread_mutex_unlock(&g_v.lock);
                    opened_at = now;
                    frag_n = dev.frag_bytes / 2;
                    if (frag_n < 64 || frag_n > 8192)
                        frag_n = PLAY_FRAG_BYTES / 2;
                    pthread_mutex_lock(&g_v.lock);
                    for (s = g_v.streams; s; s = s->next)
                        if (s->out == o->index && s->telephony && s->count > PREBUF_SAMPLES)
                            ring_drop(s, s->count - PREBUF_SAMPLES);
                    pthread_mutex_unlock(&g_v.lock);
                    LOGI(TAG, "%s playing: %u ms queued%s", o->name, sv.avail * 1000u / VQ_RATE,
                         sv.idle ? " (whole phrase)" : "");
                    need_prebuf = gap = 0;
                    starved_since = empty_since = 0;
                    frags = fills = trimmed = 0;
                    wrote_at = now;
                    tl_reset(&ref_tl);
                    tl_report_reset(&ref_tl);
                } else if (++fails < OPEN_TRIES) {
                    retry_at = now + OPEN_FAST_MS * 1000u;
                } else {
                    retry_at = now + OPEN_RETRY_MS * 1000u;
                    if (!(sds && g_v.mic_open)) {
                        unsigned lost;
                        pthread_mutex_lock(&g_v.lock);
                        lost = give_up_locked(o, now);
                        pthread_mutex_unlock(&g_v.lock);
                        LOGW(TAG, "voice.%s.given_up: %s did not open %d times under %s: %u ms dropped, nothing "
                                  "queued for it for %d s (%s is released)", sds ? "fabsds" : "fabnavi", o->name,
                             fails, o->conn_name, lost * 1000u / VQ_RATE, OPEN_GIVEUP_MS / 1000, o->conn_name);
                        fails = 0;
                        retry_at = now;
                    }
                }
            }
            {
                uint64_t dl = 0;
                if (sv.avail > 0 || sv.busy) {
                    dl = now + 10000u;
                } else if (keep && !held && hold_tries < HOLD_TRIES && !conn) {
                    dl = hold_at > now ? hold_at : now + 10000u;
                }
                voice_wait_until(seq, dl);
            }
            continue;
        }

        if (!conn) {
            LOGI(TAG, "connection %s gone while playing: %s stopped, %u ms kept queued", o->conn_name, o->name,
                 sv.avail * 1000u / VQ_RATE);
            if (keep && g_dev_ops->rest(&dev, 0) == 0)
                held = 1;
            else
                g_dev_ops->close(&dev);
            open = 0;
            need_prebuf = 1;
            continue;
        }
        if (need_prebuf) {
            if (sv.avail < PREBUF_SAMPLES && !sv.idle) {
                sleep_ms(5);
                continue;
            }
            need_prebuf = 0;
        }
        /* Siri's next phrase after silence: its prebuffer first (or all of it), the silence goes on meanwhile. */
        if (gap && (!siri || sv.avail >= PREBUF_SAMPLES || (sv.avail > 0 && sv.idle)))
            gap = 0;
        fill = 0;
        /* A call or Siri: FABSDS about to run dry is given silence rather than an underrun (CALL_LOW_MS). Asked at
         * most every 16 ms: a device that took a fragment that recently is not empty. */
        if (((sds && sv.call) || siri) && (gap || sv.avail < (unsigned)frag_n) && now - wrote_at >= 16000u) {
            int q = g_dev_ops->queued(&dev);
            fill = q >= 0 && q < VQ_RATE * CALL_LOW_MS / 1000;
            if (fill && siri && sv.avail == 0 && sv.idle)
                gap = 1;
        }
        if ((!gap && (sv.avail >= (unsigned)frag_n || (sv.avail > 0 && sv.idle))) || fill) {
            int i;
            int held_q = sds && sv.call ? g_dev_ops->queued(&dev) : -1;
            fills += (unsigned long)fill;
            memset(acc, 0, sizeof(int32_t) * (size_t)frag_n);
            pthread_mutex_lock(&g_v.lock);
            for (s = g_v.streams; s; s = s->next) {
                if (s->out != o->index || gap)
                    continue;
                /* A call: more than the prebuffer and CALL_RING_MAX in FABSDS and the ring together is dropped
                 * from the ring, oldest first, down to the prebuffer (at least a fragment kept to write now). */
                if (held_q >= 0 && s->telephony && (unsigned)held_q + s->count > PREBUF_SAMPLES + CALL_RING_MAX) {
                    unsigned drop = (unsigned)held_q + s->count - PREBUF_SAMPLES;
                    unsigned keep = s->count < (unsigned)frag_n ? s->count : (unsigned)frag_n;
                    if (drop > s->count - keep)
                        drop = s->count - keep;
                    ring_drop(s, drop);
                    s->overflow += drop;
                    trimmed += drop;
                }
                ring_mix(s, acc, (unsigned)frag_n);
            }
            pthread_mutex_unlock(&g_v.lock);
            for (i = 0; i < frag_n; i++)   /* a short tail is padded with silence */
                frag[i] = sat16(acc[i]);
            if (g_dev_ops->write(&dev, frag, frag_n) != 0) {
                LOGW(TAG, "%s write failed after %lu fragments: closed, retry in %d ms", o->name, frags,
                     OPEN_RETRY_MS);
                g_dev_ops->close(&dev);
                open = 0;
                need_prebuf = 1;
                retry_at = now + OPEN_RETRY_MS * 1000u;
                continue;
            }
            frags++;
            wrote_at = now;
            starved_since = empty_since = 0;
            if (sds) {
                /* The fragment is the last frag_n of what the device holds now: it plays from there. */
                int q = g_dev_ops->queued(&dev);
                uint64_t ns = aec_slot(now_us());
                uint64_t slot = tl_place(&ref_tl, ns + (uint64_t)(q > frag_n ? q - frag_n : 0), q >= 0, frag_n,
                                         dev.xruns);
                aec_ref_put(slot, frag, frag_n, ns);
                said_put(slot, frag, frag_n);
                if (sv.call) {
                    struct vq_qstat qs;
                    if (!call_at) {
                        call_at = now;
                        call_fills = fills, call_xruns = dev.xruns, call_trimmed = trimmed;
                        call_qmin = 1 << 30, call_qmax = -1;
                        memset(&call_qr, 0, sizeof(call_qr));
                    }
                    if (q >= 0 && q < call_qmin)
                        call_qmin = q;
                    if (q > call_qmax)
                        call_qmax = q;
                    if (g_dev_ops->qstat && g_dev_ops->qstat(&dev, &qs) == 0)
                        qr_add(&call_qr, &qs, (long)sv.avail, now, dev.xruns);
                    if (now - call_at >= 10000000u) {
                        char qt[640];
                        qr_text(&call_qr, qt, sizeof(qt));
                        LOGI(TAG, "%s in a call, %lu ms: %lu underruns, %lu fragments of silence, %lu ms dropped; "
                                  "queued after a write %d..%d ms; %s", o->name, (unsigned long)((now - call_at) / 1000u),
                             dev.xruns - call_xruns, fills - call_fills, (trimmed - call_trimmed) * 1000ul / VQ_RATE,
                             call_qmin < (1 << 30) ? call_qmin * 1000 / VQ_RATE : -1, call_qmax * 1000 / VQ_RATE, qt);
                        call_at = 0;
                    }
                } else {
                    call_at = 0;
                }
            }
            continue;
        }
        if (siri && (gap || (sv.avail == 0 && sv.idle))) {
            empty_since = starved_since = 0;    /* between Siri's phrases: kept running until the microphone closes */
        } else if (sv.avail == 0 && sv.idle) {
            if (!empty_since)
                empty_since = now;
            if (now - empty_since >= CLOSE_IDLE_MS * 1000u) {
                if (keep && g_dev_ops->rest(&dev, 1) == 0)
                    held = 1;
                else
                    g_dev_ops->drain_close(&dev);
                open = 0;
                need_prebuf = 1;
                LOGI(TAG, "%s played out: %lu fragments in %lu ms, %lu underruns, "
                          "%lu rebuffers, echo reference placed again after %lu xruns (locked, the queue said "
                          "%+ld..%+ld ms from it); a call or Siri: %lu fragments of silence for a FABSDS about to run "
                          "dry, %lu ms dropped behind a full one", o->name,
                     frags, (unsigned long)((now - opened_at) / 1000u), dev.xruns, starves, ref_tl.resyncs,
                     slots_ms(ref_tl.err_min), slots_ms(ref_tl.err_max), fills, trimmed * 1000ul / VQ_RATE);
                continue;
            }
        } else {
            /* A stream is still sending but is behind: let the device run dry
             * rather than stutter, then build the prebuffer again. */
            empty_since = 0;
            if (!starved_since)
                starved_since = now;
            else if (now - starved_since >= STARVE_MS * 1000u) {
                need_prebuf = 1;
                starves++;
                starved_since = 0;
            }
        }
        sleep_ms(5);
    }
    if (open || held)
        g_dev_ops->close(&dev);
    if (sds)
        g_v.sds_playing = 0;
    o->busy = 0;
    free(frag);
    free(acc);
    return NULL;
}

/* ======================= capture thread ======================= */

struct mic_state {
    int gen, active, rate, channels, spp;
    struct cp_opus_encoder *enc;   /* NULL: LPCM */
    struct vq_resampler *rs;
    int16_t *acc;                  /* samples at the mic rate, waiting for a full packet */
    int acc_n, acc_cap;
    uint8_t pkt[MIC_PACKET_BYTES_MAX];
    unsigned long sent, failed, live, silent;
    uint64_t stats_at;
    /* level of the voice sent: whole stretch, and the quietest / loudest 100 ms (hum is steady, speech is not) */
    double sum, sq, wsq;
    unsigned long count, clipped, wn;
    double rms_min, rms_max;
    /* echo canceller (aec.h): open while the uplink is; its output lags the mic by one frame */
    struct aec *aec;
    int aec_frame, aec_in, aec_outn;
    int16_t *aec_mic, *aec_ref, *aec_out, *ref_blk;
    unsigned long aec_frames, aec_far, ref_samples, ref_got;
    double aec_e_mic, aec_e_out;   /* energy of the frames with far-end sound, before and after */
    uint64_t aec_us;               /* time spent in process */
    struct timeline cap_tl;        /* where each FACBMIC block was captured (cap_main) */
    struct aec_delay *dt;          /* where the echo is (aec_delay.h): fed the raw mic and the reference as placed */
    int16_t *ref_raw;              /* the reference as placed, for the tracker */
    int ref_shift;                 /* samples the reference is read earlier than placed (negative: later) */
    unsigned long shift_jumps;
    int mute;                      /* Siri without the canceller: silence while its speech is heard (SAID_MIN) */
    int muted;                     /* ... the last block was */
    int echo_kept;                 /* this call's echo kept for the next call (echo_keep): 1 = kept, 2 = also to save */
};

/* The canceller used; the host tests put a fake one here. */
static const struct aec_ops *g_aec_ops = &aec_sse_ops;

/* Initial reference lag (ref_shift, samples) for a new call: seeded from the previous call's early echo delay
 * so libsse converges within a few seconds instead of waiting for the tracker to lock from 0 ms. The echo delay
 * drifts by about -2 ms/s during a call, so the early value (at the first 10 s stats tick or call end) is saved
 * in CPL_ECHO_MS_TXT for subsequent calls and restarts; before any call has measured it, ECHO_START_MS is used. */
#define ECHO_START_MS 425              /* initial seed (ms) before the first call measures the audio path's echo lag */
#define ECHO_SAVED_MAX_MS 600          /* the tracker's range */
static int g_echo_shift;
static int g_echo_loaded;              /* 0: CPL_ECHO_MS_TXT not read yet */
static const char *g_echo_from = "";
static const char *g_echo_txt = CPL_ECHO_MS_TXT;   /* the host tests put another path here */

static void echo_load(void)
{
    FILE *f;
    int ms;
    if (g_echo_loaded)
        return;
    g_echo_loaded = 1;
    g_echo_shift = ECHO_START_MS * AEC_RATE / 1000 - ECHO_PRE_SAMPLES;
    g_echo_from = "no call measured yet: built-in default";
    f = fopen(g_echo_txt, "r");
    if (!f)
        return;
    if (fscanf(f, "%d", &ms) == 1 && ms >= -ECHO_SAVED_MAX_MS && ms <= ECHO_SAVED_MAX_MS) {
        g_echo_shift = ms * AEC_RATE / 1000 - ECHO_PRE_SAMPLES;
        g_echo_from = "where an earlier call's echo was, " CPL_ECHO_MS_TXT;
    } else {
        LOGW(TAG, "%s does not hold an echo delay of -%d..%d ms: not used", g_echo_txt, ECHO_SAVED_MAX_MS,
             ECHO_SAVED_MAX_MS);
    }
    fclose(f);
}

/* This call's echo, once the tracker is sure of it, for the next call (once a call). */
static void echo_keep(struct mic_state *m)
{
    struct aec_delay_est e;
    if (!m->dt || m->echo_kept)
        return;
    aec_delay_get(m->dt, &e);
    if (!e.locked)
        return;
    g_echo_shift = m->ref_shift;
    g_echo_loaded = 1;
    g_echo_from = "where the last call's echo was";
    m->echo_kept = 2;
}

/* At the call's end, off the audio path's busy part: the kept echo to CPL_ECHO_MS_TXT. */
static void echo_save(struct mic_state *m)
{
    FILE *f;
    int ok;
    if (m->echo_kept != 2)
        return;
    m->echo_kept = 1;
    f = fopen(g_echo_txt, "w");
    ok = f && fprintf(f, "%d\n", (g_echo_shift + ECHO_PRE_SAMPLES) * 1000 / AEC_RATE) > 0;
    if (f && fclose(f) != 0)
        ok = 0;
    if (!ok)
        LOGW(TAG, "%s not written (%s): the first call after a restart starts as if none was measured", g_echo_txt,
             strerror(errno));
}

static void aec_stop(struct mic_state *m)
{
    echo_keep(m);
    echo_save(m);
    if (m->aec)
        g_aec_ops->close(m->aec);
    m->aec = NULL;
    free(m->aec_mic);
    free(m->aec_ref);
    free(m->aec_out);
    free(m->ref_blk);
    free(m->ref_raw);
    aec_delay_free(m->dt);
    m->dt = NULL;
    m->aec_mic = m->aec_ref = m->aec_out = m->ref_blk = m->ref_raw = NULL;
}

static void aec_stats_reset(struct mic_state *m)
{
    m->aec_frames = m->aec_far = m->ref_samples = m->ref_got = 0;
    m->aec_e_mic = m->aec_e_out = 0;
    m->aec_us = 0;
}

/* At the start of an uplink; siri: not a call, no canceller (siri_mute). */
static void aec_start(struct mic_state *m, int siri)
{
    uint64_t t0 = now_us();
    aec_stop(m);
    aec_stats_reset(m);
    echo_load();
    m->mute = m->muted = 0;
    m->ref_shift = g_echo_shift;
    m->shift_jumps = 0;
    m->echo_kept = 0;
    tl_report_reset(&m->cap_tl);
    if (siri) {
        m->mute = 1;
        LOGI(TAG, "Siri: the microphone is silent while Siri's speech plays and %d ms after (no echo canceller)",
             SAID_TAIL * 1000 / VQ_RATE);
        return;
    }
    m->aec = g_aec_ops->open();
    if (!m->aec) {
        LOGW(TAG, "echo canceller %s not available: the microphone is sent as it is", g_aec_ops->name);
        return;
    }
    m->aec_frame = g_aec_ops->frame(m->aec);
    m->aec_mic = malloc(sizeof(int16_t) * AEC_FRAME_MAX);
    m->aec_ref = malloc(sizeof(int16_t) * AEC_FRAME_MAX);
    m->aec_out = calloc((size_t)AEC_FRAME_MAX * 2 + 16384 / VQ_CAPTURE_VOICES, sizeof(int16_t));
    m->ref_blk = malloc(16384 / VQ_CAPTURE_VOICES);
    m->ref_raw = malloc(16384 / VQ_CAPTURE_VOICES);
    m->dt = aec_delay_new();
    if (m->aec_frame < 1 || m->aec_frame > AEC_FRAME_MAX || !m->aec_mic || !m->aec_ref || !m->aec_out || !m->ref_blk ||
        !m->ref_raw || !m->dt) {
        LOGE(TAG, "echo canceller %s: frame of %d samples (or no memory): not used", g_aec_ops->name, m->aec_frame);
        aec_stop(m);
        return;
    }
    m->aec_in = 0;
    m->aec_outn = m->aec_frame;    /* one frame of silence first: the output lags by a frame */
    LOGI(TAG, "echo canceller %s on: %d Hz, %d samples per frame, opened in %lu ms; reference read %+d ms (%s)",
         g_aec_ops->name, AEC_RATE, m->aec_frame, (unsigned long)((now_us() - t0) / 1000u),
         -m->ref_shift * 1000 / AEC_RATE, g_echo_from);
}

static double energy(const int16_t *s, int n)
{
    double e = 0;
    int i;
    for (i = 0; i < n; i++)
        e += (double)s[i] * s[i];
    return e;
}

/* The tracker's word on where the echo is, and the reference moved there: at once for a big move, else a few samples
 * a block so the canceller follows a drift without starting over. */
static void echo_follow(struct mic_state *m)
{
    struct aec_delay_est e;
    int target, diff;
    aec_delay_get(m->dt, &e);
    if (!e.locked)
        return;
    target = e.delay - ECHO_PRE_SAMPLES;
    diff = target - m->ref_shift;
    if (diff > ECHO_JUMP_SAMPLES || diff < -ECHO_JUMP_SAMPLES) {
        m->ref_shift = target;
        m->shift_jumps++;
        LOGI(TAG, "echo canceller: the echo is %+d ms after the reference (confidence %.1f): reference read %+d ms "
                  "(move %lu)", e.delay * 1000 / AEC_RATE, e.conf, -m->ref_shift * 1000 / AEC_RATE, m->shift_jumps);
    } else if (diff > 0) {
        m->ref_shift += diff < ECHO_SLEW_SAMPLES ? diff : ECHO_SLEW_SAMPLES;
    } else if (diff < 0) {
        m->ref_shift += diff > -ECHO_SLEW_SAMPLES ? diff : -ECHO_SLEW_SAMPLES;
    }
}

static void echo_text(struct mic_state *m, char *buf, int cap)
{
    struct aec_delay_est e;
    aec_delay_get(m->dt, &e);
    if (!e.estimates)
        snprintf(buf, (size_t)cap, "echo delay: no estimate yet (%lu windows without far-end sound); reference read "
                 "%+d ms", e.quiet, -m->ref_shift * 1000 / AEC_RATE);
    else
        snprintf(buf, (size_t)cap, "echo delay: %s %+d ms after the reference (last %+d ms, confidence %.1f; %lu "
                 "estimates, %lu not sure, %lu quiet); reference read %+d ms", e.locked ? "tracked" : "not yet",
                 e.delay * 1000 / AEC_RATE, e.last * 1000 / AEC_RATE, e.conf, e.estimates, e.rejected, e.quiet,
                 -m->ref_shift * 1000 / AEC_RATE);
}

/* n mic samples captured from slot on (0: unknown) through the canceller, in place. */
static void aec_run(struct mic_state *m, int16_t *mono, int n, uint64_t slot)
{
    int i = 0, F = m->aec_frame;
    if (slot) {
        (void)aec_ref_get(slot, m->ref_raw, n);
        (void)aec_delay_push(m->dt, mono, m->ref_raw, n);
        echo_follow(m);
        m->ref_got += (unsigned long)aec_ref_get((uint64_t)((int64_t)slot - (int64_t)m->ref_shift), m->ref_blk, n);
    }
    else
        memset(m->ref_blk, 0, sizeof(int16_t) * (size_t)n);
    m->ref_samples += (unsigned long)n;
    while (i < n) {
        int k = n - i < F - m->aec_in ? n - i : F - m->aec_in;
        memcpy(m->aec_mic + m->aec_in, mono + i, sizeof(int16_t) * (size_t)k);
        memcpy(m->aec_ref + m->aec_in, m->ref_blk + i, sizeof(int16_t) * (size_t)k);
        m->aec_in += k;
        i += k;
        if (m->aec_in == F) {
            int16_t *out = m->aec_out + m->aec_outn;
            uint64_t t0 = now_us();
            if (g_aec_ops->process(m->aec, m->aec_mic, m->aec_ref, out) != 0) {
                LOGW(TAG, "echo canceller %s failed after %lu frames: off for this uplink", g_aec_ops->name,
                     m->aec_frames);
                aec_stop(m);
                return;            /* mono goes on as it is */
            }
            m->aec_us += now_us() - t0;
            m->aec_frames++;
            if (vq_peak(m->aec_ref, F) > AEC_REF_ACTIVE) {
                m->aec_far++;
                m->aec_e_mic += energy(m->aec_mic, F);
                m->aec_e_out += energy(out, F);
            }
            m->aec_outn += F;
            m->aec_in = 0;
        }
    }
    memcpy(mono, m->aec_out, sizeof(int16_t) * (size_t)n);
    m->aec_outn -= n;
    memmove(m->aec_out, m->aec_out + n, sizeof(int16_t) * (size_t)m->aec_outn);
}

/* Siri without the canceller: n samples captured from slot on, silent while Siri's speech is heard. A change takes one
 * block, so it makes no click. */
static void siri_mute(struct mic_state *m, int16_t *mono, int n, uint64_t slot)
{
    int i, mute = said_heard(slot, n);
    if (mute && m->muted)
        memset(mono, 0, sizeof(int16_t) * (size_t)n);
    else if (mute != m->muted)
        for (i = 0; i < n; i++)
            mono[i] = (int16_t)(mono[i] * (mute ? n - i : i) / n);
    m->muted = mute;
}

static void aec_log(struct mic_state *m)
{
    char extra[160], delay[256];
    double db = 0;
    if (!m->aec)
        return;
    echo_keep(m);
    extra[0] = 0;
    if (g_aec_ops->stats)
        g_aec_ops->stats(m->aec, extra, sizeof(extra));
    if (m->aec_e_out > 0 && m->aec_e_mic > 0)
        db = 10.0 * log10(m->aec_e_mic / m->aec_e_out);
    echo_text(m, delay, sizeof(delay));
    LOGI(TAG, "echo canceller %s: %lu frames (%lu us each), %lu with far-end sound: %.1f dB less on those; reference "
              "%lu of %lu samples (FABSDS played); %s; %s; mic timeline placed again after %lu xruns (locked, the queue "
              "said %+ld..%+ld ms from it)",
         g_aec_ops->name, m->aec_frames, m->aec_frames ? (unsigned long)(m->aec_us / m->aec_frames) : 0, m->aec_far, db,
         m->ref_got, m->ref_samples, extra, delay, m->cap_tl.resyncs, slots_ms(m->cap_tl.err_min),
         slots_ms(m->cap_tl.err_max));
    aec_stats_reset(m);
    tl_report_reset(&m->cap_tl);
}

static void mic_level(struct mic_state *m, const int16_t *x, int n)
{
    int i;
    for (i = 0; i < n; i++) {
        double v = x[i];
        m->sum += v;
        m->sq += v * v;
        m->wsq += v * v;
        if (x[i] > 32000 || x[i] < -32000)
            m->clipped++;
        m->count++;
        if (++m->wn >= VQ_RATE / 10) {
            double r = sqrt(m->wsq / (double)m->wn);
            if (r < m->rms_min || m->rms_min < 0)
                m->rms_min = r;
            if (r > m->rms_max)
                m->rms_max = r;
            m->wsq = 0;
            m->wn = 0;
        }
    }
}

static void mic_level_reset(struct mic_state *m)
{
    m->sum = m->sq = m->wsq = 0;
    m->count = m->clipped = m->wn = 0;
    m->rms_min = -1;
    m->rms_max = 0;
}

static void mic_reset(struct mic_state *m)
{
    aec_stop(m);
    cp_opus_encoder_close(m->enc);
    m->enc = NULL;
    vq_resampler_free(m->rs);
    m->rs = NULL;
    m->acc_n = 0;
    m->active = 0;
}

/* Of FACBMIC's four voices only voice 1 (0-based; channel 2 in 1-based BMW speech config) is ever sent: it is the
 * microphone. Voice 2 is the internal amplifier's playback reference (prompts and speech), so sending it when voice 1 is
 * silent would give the far end its own voice back. The others are only measured, for the log. */
struct cap_voice_diag {
    int seen;
    int vmin[VQ_CAPTURE_VOICES], vmax[VQ_CAPTURE_VOICES];
    int v2_play_peak, v2_idle_peak;
};

static void cap_diag_reset(struct cap_voice_diag *d)
{
    int v;
    d->seen = 0;
    for (v = 0; v < VQ_CAPTURE_VOICES; v++) {
        d->vmin[v] = 32767;
        d->vmax[v] = -32768;
    }
    d->v2_play_peak = 0;
    d->v2_idle_peak = 0;
}

static void cap_diag_add(struct cap_voice_diag *d, const int16_t *raw, int frames, int sds_playing)
{
    int i, v;
    for (i = 0; i < frames; i++) {
        for (v = 0; v < VQ_CAPTURE_VOICES; v++) {
            int s = raw[i * VQ_CAPTURE_VOICES + v];
            if (s < d->vmin[v])
                d->vmin[v] = s;
            if (s > d->vmax[v])
                d->vmax[v] = s;
            if (v == 2) {
                int a = s < 0 ? -s : s;
                if (sds_playing) {
                    if (a > d->v2_play_peak)
                        d->v2_play_peak = a;
                } else {
                    if (a > d->v2_idle_peak)
                        d->v2_idle_peak = a;
                }
            }
        }
    }
    if (frames > 0)
        d->seen = 1;
}

static void cap_dev_stat_fmt(struct vq_dev *dev, char *buf, size_t cap)
{
#ifdef __QNX__
    snd_pcm_channel_status_t st;
    if (!dev || !dev->h) {
        buf[0] = 0;
        return;
    }
    memset(&st, 0, sizeof(st));
    st.channel = SND_PCM_CHANNEL_CAPTURE;
    if (A.status((snd_pcm_t *)dev->h, &st) < 0) {
        snprintf(buf, cap, "; io-audio status err");
        return;
    }
    snprintf(buf, cap, "; io-audio st=%d count=%d frag=%d scount=%lu overrun=%d",
             (int)st.status, (int)st.count, (int)st.frag, (unsigned long)st.scount, (int)st.overrun);
#else
    (void)dev;
    if (cap > 0)
        buf[0] = 0;
#endif
}

static void mic_stats(struct mic_state *m, const int peaks[VQ_CAPTURE_VOICES], int dev_open,
                      const struct cap_voice_diag *diag, struct vq_dev *dev, unsigned long *xruns_last)
{
    unsigned long xruns = dev && xruns_last ? dev->xruns - *xruns_last : 0;
    if (dev && xruns_last)
        *xruns_last = dev->xruns;
    LOGI(TAG, "microphone: %lu packets sent (%lu failed), %lu with FACBMIC audio, %lu silence "
              "(no 0x31 or no FACBMIC); FACBMIC %s, peaks per voice %d/%d/%d/%d (voice %d is sent); its level: mean %d, rms %d, "
              "100 ms windows %d..%d, %lu of %lu samples clipped",
         m->sent, m->failed, m->live, m->silent, dev_open ? "open" : "not open", peaks[0],
         peaks[1], peaks[2], peaks[3], VQ_CAPTURE_VOICE, m->count ? (int)(m->sum / (double)m->count) : 0,
         m->count ? (int)sqrt(m->sq / (double)m->count) : 0, (int)m->rms_min, (int)m->rms_max, m->clipped, m->count);
    if (diag && diag->seen) {
        char stbuf[96];
        cap_dev_stat_fmt(dev_open ? dev : NULL, stbuf, sizeof(stbuf));
        LOGI(TAG, "microphone voices (min..max): v0=%d..%d v1=%d..%d v2=%d..%d (FABSDS play=%d idle=%d) v3=%d..%d; "
                  "HSCT 0x2e=%d(state=%d,ever=%d) phone_bt=%d; FACBMIC xruns=%lu%s",
             diag->vmin[0], diag->vmax[0], diag->vmin[1], diag->vmax[1], diag->vmin[2], diag->vmax[2],
             diag->v2_play_peak, diag->v2_idle_peak, diag->vmin[3], diag->vmax[3],
             g_v.hsct_mic_listed, g_v.hsct_mic_state, g_v.hsct_mic_ever, g_v.hsct_bt, xruns, stbuf);
    }
    mic_level_reset(m);
    aec_log(m);
}

/* Capture thread. mono: frames at 16 kHz, captured from slot on (aec_slot; 0 = not from FACBMIC); live: real
 * FACBMIC audio under 0x31. */
static void mic_feed(struct mic_state *m, int16_t *mono, int frames, int live, uint64_t slot)
{
    int gen, codec, rate, channels, n, telephony;
    voice_mic_sink sink;
    if (!g_v.mic_open) {
        if (m->active)
            LOGI(TAG, "microphone uplink ended: %lu packets sent, %lu failed", m->sent, m->failed);
        mic_reset(m);
        return;
    }
    pthread_mutex_lock(&g_v.lock);
    gen = g_v.mic_gen;
    codec = g_v.mic_codec;
    rate = g_v.mic_rate;
    channels = g_v.mic_channels;
    sink = g_v.mic_sink;
    telephony = g_v.mic_telephony;
    pthread_mutex_unlock(&g_v.lock);
    if (!m->active || gen != m->gen) {
        mic_reset(m);
        m->gen = gen;
        m->active = 1;
        m->rate = rate;
        m->channels = channels < 1 ? 1 : channels;
        m->rs = vq_resampler_new(VQ_RATE, rate);
        if (codec == VOICE_OPUS) {
            m->channels = 1;
            m->enc = cp_opus_encoder_open(rate);
            m->spp = m->enc ? cp_opus_encoder_frame(m->enc) : 0;
        } else {
            m->spp = rate * MIC_PACKET_MS / 1000;
            if (m->spp * m->channels * 2 > MIC_PCM_BYTES_MAX)
                m->spp = MIC_PCM_BYTES_MAX / (2 * m->channels);
        }
        mic_level_reset(m);
        m->sent = m->failed = m->live = m->silent = 0;
        m->stats_at = now_us() + MIC_STATS_MS * 1000u;
        if (!m->rs || m->spp < 1)
            LOGE(TAG, "microphone: %s %d Hz not supported (or no memory), nothing is sent", codec_str(codec), rate);
        else if (m->enc)
            LOGI(TAG, "microphone uplink: FACBMIC voice %d, 16000 -> %d Hz, 1 ch, Opus, %d samples (%.2f ms) per packet",
                 VQ_CAPTURE_VOICE, rate, m->spp, m->spp * 1000.0 / rate);
        else
            LOGI(TAG, "microphone uplink: FACBMIC voice %d, 16000 -> %d Hz, %d ch, LPCM, %d samples (%.2f ms, %d bytes) "
                      "per packet",
                 VQ_CAPTURE_VOICE, rate, m->channels, m->spp, m->spp * 1000.0 / rate, m->spp * m->channels * 2);
        /* Siri too (siri_mute): the phone keeps the microphone open while Siri speaks. */
        if (m->rs && m->spp >= 1)
            aec_start(m, !telephony);
    }
    if (!m->rs || m->spp < 1 || !sink)
        return;
    if (live) {
        mic_level(m, mono, frames);
        if (m->aec)
            aec_run(m, mono, frames, slot);
        else if (m->mute)
            siri_mute(m, mono, frames, slot);
    } else
        memset(mono, 0, sizeof(int16_t) * (size_t)frames);
    n = vq_resampler_max_out(m->rs, frames);
    if (m->acc_n + n > m->acc_cap) {
        int16_t *p = realloc(m->acc, sizeof(int16_t) * (size_t)(m->acc_n + n + m->spp));
        if (!p)
            return;
        m->acc = p;
        m->acc_cap = m->acc_n + n + m->spp;
    }
    m->acc_n += vq_resampler_run(m->rs, mono, frames, m->acc + m->acc_n, m->acc_cap - m->acc_n);
    while (m->acc_n >= m->spp) {
        int bytes = m->spp * m->channels * 2;
        if (m->enc)
            bytes = cp_opus_encode(m->enc, m->acc, m->pkt, sizeof(m->pkt));
        else
            vq_mono_to_be16(m->acc, m->spp, m->channels, m->pkt);
        if (bytes > 0 && sink(m->pkt, (size_t)bytes, m->spp) == 0)
            m->sent++;
        else
            m->failed++;
        if (live)
            m->live++;
        else
            m->silent++;
        m->acc_n -= m->spp;
        memmove(m->acc, m->acc + m->spp, sizeof(int16_t) * (size_t)m->acc_n);
    }
}

/* The CIC's microphone input and FPGA audio mux register 0x44 / reset / version as BMW's software set them,
 * plus read-only speech environment facts (ASN program, SVS SWT marker, nosvs.on, SSE mic-sensitivity symlink,
 * and HSCT 0x2e/phone status), for the log only. */
#ifndef VQ_SWT0017_PATH
#define VQ_SWT0017_PATH "/mnt/persistency/00170001.swt"
#endif
#ifndef VQ_BSD_LINK_PATH
#define VQ_BSD_LINK_PATH "/etc/bmw_l6_sse_vr.bsd"
#endif
#ifdef __QNX__
#include <devctl.h>
#include <fcntl.h>
static int sysreg_read_qnx(const char *path, unsigned *v)
{
    int rc, fd = open(path, O_RDONLY);
    if (fd < 0)
        return errno;
    rc = devctl(fd, 0x40040501, v, sizeof(*v), 0);
    close(fd);
    return rc;
}
static int (*g_sysreg_read)(const char *path, unsigned *v) = sysreg_read_qnx;
#else
static int sysreg_read_stub(const char *path, unsigned *v)
{
    (void)path; (void)v;
    return -1;
}
static int (*g_sysreg_read)(const char *path, unsigned *v) = sysreg_read_stub;
#endif
static void sysreg_fmt(const char *path, int hex, char *buf, size_t cap)
{
    unsigned v = 0;
    int rc = g_sysreg_read ? g_sysreg_read(path, &v) : -1;
    if (rc == 0)
        snprintf(buf, cap, hex ? "0x%02x" : "%u", v);
    else
        snprintf(buf, cap, "err(%d)", rc);
}
static void mic_input_log(void)
{
    char mic_en[16], navi_lp[16], amp_sel[16], tdm_en[16], mux_sds[16], mux_nav[16], dac_rst[16];
    char ver_y[16], ver_m[16], ver_d[16], ver_c[16];
    char bsd_raw[128];
    const char *bsd = "none";
    ssize_t blen;
    int swt0017, nosvs;
    sysreg_fmt("/dev/sysregs/MicMostEn", 0, mic_en, sizeof(mic_en));
    sysreg_fmt("/dev/sysregs/Mux2NaviLp", 0, navi_lp, sizeof(navi_lp));
    sysreg_fmt("/dev/sysregs/HuAmpSel", 0, amp_sel, sizeof(amp_sel));
    sysreg_fmt("/dev/sysregs/TdmIfEn", 0, tdm_en, sizeof(tdm_en));
    sysreg_fmt("/dev/sysregs/MuxSds", 0, mux_sds, sizeof(mux_sds));
    sysreg_fmt("/dev/sysregs/MuxNav", 0, mux_nav, sizeof(mux_nav));
    sysreg_fmt("/dev/sysregs/DacAdcRst", 0, dac_rst, sizeof(dac_rst));
    sysreg_fmt("/dev/sysregs/FpgaVerYear", 1, ver_y, sizeof(ver_y));
    sysreg_fmt("/dev/sysregs/FpgaVerMonth", 1, ver_m, sizeof(ver_m));
    sysreg_fmt("/dev/sysregs/FpgaVerDay", 1, ver_d, sizeof(ver_d));
    sysreg_fmt("/dev/sysregs/FpgaVerCode", 1, ver_c, sizeof(ver_c));
    LOGI(TAG, "microphone input: MicMostEn=%s (1 MOST, 0/2 internal) Mux2NaviLp=%s HuAmpSel=%s TdmIfEn=%s "
              "MuxSds=%s MuxNav=%s DacAdcRst=%s fpga=%s/%s/%s/%s",
         mic_en, navi_lp, amp_sel, tdm_en, mux_sds, mux_nav, dac_rst, ver_y, ver_m, ver_d, ver_c);
    swt0017 = access(VQ_SWT0017_PATH, F_OK) == 0 ? 1 : 0;
    nosvs = access(CPL_NOSVS_ON, F_OK) == 0 ? 1 : 0;
    blen = readlink(VQ_BSD_LINK_PATH, bsd_raw, sizeof(bsd_raw) - 1);
    if (blen > 0) {
        const char *slash;
        bsd_raw[blen] = 0;
        slash = strrchr(bsd_raw, '/');
        bsd = slash ? slash + 1 : bsd_raw;
    }
    LOGI(TAG, "microphone env: asn=%d swt0017=%d nosvs=%d bsd=%s; HSCT 0x2e=%d(state=%d,ever=%d) phone_bt=%d",
         g_v.asn, swt0017, nosvs, bsd, g_v.hsct_mic_listed, g_v.hsct_mic_state, g_v.hsct_mic_ever, g_v.hsct_bt);
}

static void *cap_main(void *arg)
{
    struct vq_dev dev;
    struct mic_state m;
    struct cap_voice_diag diag;
    int open = 0, peaks[VQ_CAPTURE_VOICES] = {0, 0, 0, 0};
    int rested = 0, rest_failed = 0, read_wait = 100, input_gen = -1;
    unsigned hsct_seen = 0;
    unsigned long xruns_last = 0;
    uint64_t retry_at = 0, next_tick = 0, last_data = 0, prepare_at = now_us() + AEC_PREPARE_MS * 1000u;
    int16_t *raw = malloc(16384), *mono = malloc(16384 / VQ_CAPTURE_VOICES);
    (void)arg;
    memset(&dev, 0, sizeof(dev));
    memset(&m, 0, sizeof(m));
    cap_diag_reset(&diag);
    m.gen = -1;
    hsct_seen = g_v.hsct_gen;
    if (!raw || !mono) {
        LOGE(TAG, "capture thread: no memory");
        free(raw);
        free(mono);
        return NULL;
    }
    while (g_v.run) {
        unsigned seq;
        int want, frames = 0, live = 0, v;
        uint64_t now = now_us(), slot = 0;
        pthread_mutex_lock(&g_v.lock);
        seq = g_v.wake_seq;
        want = g_v.capture_want || g_v.mic_open;
        pthread_mutex_unlock(&g_v.lock);
        if (prepare_at && now >= prepare_at && !g_v.mic_open && !m.active) {
            prepare_at = 0;
            if (g_aec_ops->prepare)
                g_aec_ops->prepare();
            now = now_us();
        }
        if (want && !open && now >= retry_at) {
            if (g_dev_ops->open(&dev, 1, VQ_CAP_DEV) == 0) {
                open = 1;
                rested = 0;
                last_data = now;
                tl_reset(&m.cap_tl);
                LOGI(TAG, "FACBMIC open and kept open while CarPlay is shown");
            } else {
                retry_at = now + CAP_RETRY_MS * 1000u;
            }
        } else if (!want && open) {
            g_dev_ops->close(&dev);
            open = 0;
            LOGI(TAG, "FACBMIC closed (picture gone, microphone closed)");
        }
        /* Held for CarPlay while the phone has no microphone open: nothing uses what FACBMIC captures, so it is
         * rested (open and prepared, not capturing) instead of read and dropped every fragment. Reading it cost
         * several per cent of the SH4: a select, a read and a status call to io-audio each time, and libasound's
         * rate conversion of all four voices. A device that cannot be rested is read as before. */
        if (open && !g_v.mic_open && !rest_failed) {
            if (!rested) {
                if (g_dev_ops->rest(&dev, 0) == 0) {
                    rested = 1;
                    LOGI(TAG, "FACBMIC rested while the phone's microphone is closed (still open)");
                } else {
                    rest_failed = 1;
                    LOGW(TAG, "FACBMIC could not be rested: it is read all the time instead");
                }
            }
            if (rested) {
                if (m.active) {
                    mic_stats(&m, peaks, open, &diag, &dev, &xruns_last);
                    memset(peaks, 0, sizeof(peaks));
                    cap_diag_reset(&diag);
                    mic_feed(&m, mono, 0, 0, 0);   /* logs the end of the uplink */
                }
                voice_wait_until(seq, prepare_at);
                continue;
            }
        }
        if (open && rested) {   /* the phone opened the microphone: the first read starts the capture again */
            rested = 0;
            last_data = now;
            tl_reset(&m.cap_tl);
            read_wait = 0;
            LOGI(TAG, "FACBMIC capturing again for the phone's microphone");
        }
        if (open) {
            int bytes = dev.frag_bytes > 16384 ? 16384 : dev.frag_bytes;
            int n = g_dev_ops->read(&dev, raw, bytes, read_wait);
            read_wait = 100;
            if (n < 0) {
                g_dev_ops->close(&dev);
                open = 0;
                retry_at = now + CAP_RETRY_MS * 1000u;
                continue;
            }
            frames = n / (2 * VQ_CAPTURE_VOICES);
            if (frames > 0) {
                last_data = now;
                live = g_v.out[VQ_OUT_SDS].conn;
                for (v = 0; v < VQ_CAPTURE_VOICES; v++) {
                    vq_take_voice(raw, frames, VQ_CAPTURE_VOICES, v, mono);
                    int p = vq_peak(mono, frames);
                    if (live && g_v.mic_open && p > peaks[v])
                        peaks[v] = p;
                }
                if (live && g_v.mic_open) {
                    cap_diag_add(&diag, raw, frames, g_v.sds_playing);
                    if (input_gen != g_v.mic_gen) {
                        input_gen = g_v.mic_gen;       /* once an uplink */
                        hsct_seen = g_v.hsct_gen;
                        mic_input_log();
                    } else if (hsct_seen != g_v.hsct_gen) {
                        hsct_seen = g_v.hsct_gen;
                        LOGI(TAG, "microphone HSCT changed: 0x2e=%d(state=%d,ever=%d) phone_bt=%d",
                             g_v.hsct_mic_listed, g_v.hsct_mic_state, g_v.hsct_mic_ever, g_v.hsct_bt);
                    }
                }
                vq_take_voice(raw, frames, VQ_CAPTURE_VOICES, VQ_CAPTURE_VOICE, mono);
                {
                    /* The block ends where what is still queued in the device begins. */
                    int q = g_dev_ops->queued(&dev);
                    uint64_t end = aec_slot(now_us()) - (uint64_t)(q > 0 ? q : 0);
                    slot = tl_place(&m.cap_tl, end - (uint64_t)frames, q >= 0, frames, dev.xruns);
                }
            } else if (now - last_data > CAP_NO_DATA_MS * 1000u) {
                LOGW(TAG, "FACBMIC gives no data for %d ms: reopened", CAP_NO_DATA_MS);
                g_dev_ops->close(&dev);
                open = 0;
                retry_at = now;
                continue;
            }
            next_tick = 0;
        } else if (g_v.mic_open) {
            /* No FACBMIC: silence at the capture's pace keeps the uplink going. */
            if (!next_tick || now > next_tick + 200000u)
                next_tick = now;
            if (next_tick > now)
                sleep_ms((int)((next_tick - now + 999u) / 1000u));
            next_tick += (uint64_t)MIC_SILENCE_FRAMES * 1000000u / VQ_RATE;
            frames = MIC_SILENCE_FRAMES;
            memset(mono, 0, sizeof(int16_t) * MIC_SILENCE_FRAMES);
        } else {
            if (m.active) {
                mic_stats(&m, peaks, open, &diag, &dev, &xruns_last);
                memset(peaks, 0, sizeof(peaks));
                cap_diag_reset(&diag);
                mic_feed(&m, mono, 0, 0, 0);   /* logs the end of the uplink */
            }
            {
                uint64_t dl = prepare_at;
                if (want && retry_at && (!dl || retry_at < dl))
                    dl = retry_at;
                voice_wait_until(seq, dl);
            }
            continue;
        }
        if (m.active && !g_v.mic_open) {
            mic_stats(&m, peaks, open, &diag, &dev, &xruns_last);     /* the whole uplink, also a short one */
            memset(peaks, 0, sizeof(peaks));
            cap_diag_reset(&diag);
        }
        if (frames > 0)
            mic_feed(&m, mono, frames, live, slot);
        if (m.active && now >= m.stats_at) {
            mic_stats(&m, peaks, open, &diag, &dev, &xruns_last);
            memset(peaks, 0, sizeof(peaks));
            cap_diag_reset(&diag);
            m.stats_at = now + MIC_STATS_MS * 1000u;
        }
    }
    if (m.active)
        mic_stats(&m, peaks, open, &diag, &dev, &xruns_last);
    if (open)
        g_dev_ops->close(&dev);
    mic_reset(&m);
    free(m.acc);
    free(raw);
    free(mono);
    return NULL;
}

/* ======================= session ======================= */

/* The Asian programs (Second is CicHighAsn*): the car's own navigation, Alpine's apnnav, opens FABNavi for each of its
 * prompts and cannot while CarPlay holds it (its guidance's 0x58 is dropped after about 0.7 s and nothing is heard). There
 * FABNavi is opened only for a prompt of CarPlay's and closed when that has played out. */
#ifndef VQ_PROGRAM_DIR
#define VQ_PROGRAM_DIR CIC_PROGRAM_DIR
#endif

int voice_start(void)
{
    pthread_attr_t cap_attr;
    int rc, i, made, asn;
    if (g_v.started)
        return 0;
    g_v.streams = NULL;
    asn = cic_asn_program(VQ_PROGRAM_DIR);
    g_v.asn = asn;
    g_v.sds_playing = 0;
    g_v.hsct_mic_listed = -1;
    g_v.hsct_mic_state = -1;
    g_v.hsct_mic_ever = 0;
    g_v.hsct_bt = -1;
    for (i = 0; i < VQ_OUTS; i++) {
        g_v.out[i].conn = 0;
        g_v.out[i].busy = 0;
        g_v.out[i].unavail_until = 0;
        g_v.out[i].per_prompt = asn && g_v.out[i].index == VQ_OUT_NAV;
    }
    g_v.mic_open = 0;
    g_v.capture_want = 0;
    said_reset();
#ifdef __QNX__
    g_diag_done = 0;
#endif
    g_v.run = 1;
    for (made = 0; made < VQ_OUTS; made++)
        if (pthread_create(&g_v.out[made].tid, NULL, play_main, &g_v.out[made]) != 0)
            break;
    if (made < VQ_OUTS) {
        g_v.run = 0;
        for (i = 0; i < made; i++)
            pthread_join(g_v.out[i].tid, NULL);
        LOGE(TAG, "%s playback thread did not start: no voice", g_v.out[made].name);
        return -1;
    }
    pthread_attr_init(&cap_attr);
    pthread_attr_setstacksize(&cap_attr, CP_OPUS_STACK);   /* it encodes the microphone's Opus */
    rc = pthread_create(&g_v.cap_tid, &cap_attr, cap_main, NULL);
    pthread_attr_destroy(&cap_attr);
    if (rc != 0) {
        g_v.run = 0;
        for (i = 0; i < VQ_OUTS; i++)
            pthread_join(g_v.out[i].tid, NULL);
        LOGE(TAG, "capture thread did not start: no voice");
        return -1;
    }
    g_v.started = 1;
    LOGI(TAG, "voice output and microphone ready (FABSDS under 0x31, FABNavi under 0x58, FACBMIC; card %d)",
         VQ_CARD);
    if (asn)
        LOGI(TAG, "FABNavi opened only for a prompt and closed after it (CicHighAsn program: the car's navigation "
                  "opens it for its own prompts)");
    return 0;
}

void voice_stop(void)
{
    struct voice_stream *s;
    int i;
    if (!g_v.started)
        return;
    pthread_mutex_lock(&g_v.lock);
    g_v.run = 0;
    voice_wake_locked();
    pthread_mutex_unlock(&g_v.lock);
    for (i = 0; i < VQ_OUTS; i++)
        pthread_join(g_v.out[i].tid, NULL);
    pthread_join(g_v.cap_tid, NULL);
    pthread_mutex_lock(&g_v.lock);
    s = g_v.streams;
    g_v.streams = NULL;
    pthread_mutex_unlock(&g_v.lock);
    while (s) {
        struct voice_stream *next = s->next;
        stream_free(s);
        s = next;
    }
    g_v.started = 0;
    g_v.mic_open = 0;
    for (i = 0; i < VQ_OUTS; i++)
        g_v.out[i].busy = 0;
    LOGI(TAG, "voice stopped");
}
