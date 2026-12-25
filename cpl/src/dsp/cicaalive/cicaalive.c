/* cicaalive: live CarPlay H.264 -> TI DM642 DSP (picture only, no audio track), own dspipc writer.
 *
 * Started by CarPlay's CPPlugin (spawnl "live" <logfile> [options]). Without logfile nothing
 * is written. Stops when /dev/shmem/cpl.live.stop exists or the parent (HmiMain) exits.
 * Video-only: CarPlay audio is played via the DRA300 (libcicplay), and the DSP starts its
 * A/V clock on video alone (dspload's AVPipeReady patch). The audio ring stays unopened.
 *
 * Protocol = BMW writer_dm642.so: dspipc_create dm642.0, alloc 0x840c shm, command
 * channels 0x15/0x14, stream channel 0x20, 0x8400-byte 'MPEG' packets of MRAE
 * entries, one in flight, buffer-return ack. Input = shm ring /cpl_live
 * (avcC + length-prefixed frames), filled by libcicplay. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdarg.h>
#include <stdint.h>
#include <errno.h>
#include <fcntl.h>
#include <unistd.h>
#include <signal.h>
#include <time.h>
#include <pthread.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include "aa_ring.h"
#include "aap_paths.h"
#ifdef __QNXNTO__
#include <sys/neutrino.h>      /* ClockId */
#endif

/* libdspipc.so (/lib/libdspipc.so), prototypes from binary analysis:
 * command callback at 0x3388..0x339a: cb(r4=channel, r5=size, r6=data, r7=user);
 * buffer-return callback at 0x3438..0x3446: cb(r4=channel, r5=x, r6=user). */
typedef int (*cmd_cb)(void *ch, unsigned size, const unsigned char *data, void *user);
typedef int (*buf_cb)(void *ch, unsigned x, void *user);
typedef struct { int fd; unsigned char *ptr; int id; } dsp_mem;
int dspipc_create(const char *path, void **h);
int dspipc_destroy(void **h);
int dspipc_alloc(void *h, unsigned size, dsp_mem *m);
int dspipc_free(void *h, dsp_mem *m);
int dspipc_opencommandchannel_prio(void *h, int chan, cmd_cb cb, void *user, void **ch, int prio);
int dspipc_openstreamchannel_prio(void *h, int chan, cmd_cb msg, buf_cb buf, void *user, void **ch, int prio);
int dspipc_closechannel(void *ch);
int dspipc_sendmessage(void *ch, unsigned size, void *msg);
int dspipc_senddata(void *ch, void *desc);
int dspipc_drain(void *ch);

#define PKT 0x8400
#define DATA_MAX 0x7ff8
#define ENT_MAX 123

static FILE *g_log; static struct timespec g_t0;
static unsigned g_dbglvl = 10;      /* DSP debug level after the clock phase (dbglvl=N, 1..99) */
/* dbgburst=P/D: while the clock block drives the clock and dbglvl is under 80, temporarily raise the DSP debug level
 * to 80 for D s in every P s. This keeps normal logging at dbglvl (e.g. 10) most of the time while still sampling
 * level-80 diagnostics: avSyncSetVideoFramePTS (VBUF), Show Vid Late (CLKTRK, ring->screen), and the DSP CPU % in
 * each line header. 0 = off. */
static unsigned g_burst_p, g_burst_d;
/* Byte 1 of every SetDbgLvl (0x82) command. The DSP stores it << 8 into dbg_option_mask (DSP 2356132 0x819086a8,
 * DSP 2363004 0x81908ca8; handlers 0x81f11414 / 0x81f11614) on every SetDbgLvl, so it must be sent each time.
 * Bit 0 (mask bit 8) is the only bit the firmware reads: it disables avSync's Repeat/Skip (updateVidClk gate
 * 0x81f15f50) and disables audio-error rebasing in avSync's field clock update (2363004 0x81f17c2c, 2356132
 * 0x81f12040; called per display field by tvo's callback, 2363004 0x81f58e14). Because CarPlay sends no audio track,
 * there is no audio output PTS to rebase ref on, and leaving bit 8 clear would let Repeat hold early pictures on
 * vdd's pool frames against a drifting ref. (Skip itself is already NOP'd by dspload.) */
#define DBG_OPT 1u
/* A DSP session opens at dbglvl, so the DSP does not send its debug lines while it takes the first stream packet; the
 * A/V clock start comes from the TIME_START message (time_msg), which does not depend on the level. After a session
 * whose clock did not start, the next ones open at DBG_OPEN_RETRY, the level at which every DSP image also prints
 * "AVPipeReady"/"StartRefClk". */
#define DBG_OPEN_RETRY 100u
static unsigned g_vo_noclock;       /* DSP sessions whose clock did not start (process lifetime) */
/* "vlate=N" (ms, 1..1000): stamp each picture N ms BEFORE its arrival on the DSP clock, so it is treated as late and
 * displayed immediately rather than held. avSync holds early frames until ref reaches their PTS, whereas late frames
 * are displayed right away (late-frame skipping is NOP'd by dspload; frames more than 3 s late trigger SyncOff).
 * Replaces vlead when given. */
static unsigned g_vlate_arg;
/* "vlead=0" is valid (a picture is due at its ring arrival, so it is late by its decode time and shown immediately
 * when decoded), hence the separate "set" flag. */
static int g_vlead_set;
/* Per-stage latency figures for the "LAT" log lines (every 5 s). g_vofs_ms is how far a picture's PTS is ahead of
 * its ring arrival on the DSP clock (vlead, or -vlate), so ring -> screen = g_vofs_ms - (v - a) / 45 kHz for a
 * picture whose first "Vid Early/Late" line is seen. */
static int g_vofs_ms;
static struct {          /* main loop (live.inc) */
    unsigned vn; uint32_t vwait_max, vsend_max, gap_max; uint64_t vwait_sum, vsend_sum;
} g_lat;
static pthread_mutex_t g_latmu = PTHREAD_MUTEX_INITIALIZER;
static struct {          /* logger thread (DSP lines), under g_latmu */
    unsigned vshow_n, tu_n, es_min, es_max, cpu_max, aunderflow, lines;
    int vshow_min, vshow_max, tu_max, frm_last; long vshow_sum, tu_sum;
} g_latd;
/* Inter-arrival gaps between pictures sent (using libcicplay's ring arrival timestamp h.pts_us) in 1 ms bins,
 * tracking source frame pacing at any debug level. Reset on each LAT report; prev resets on each DSP session. */
#define ARR_BINS 256u
static struct { uint64_t prev; unsigned n, over60, max_ms, bin[ARR_BINS]; } g_arr;
static void arr_add(uint64_t at)          /* main loop: a picture sent, its ring arrival */
{
    if (at && g_arr.prev && at > g_arr.prev) {
        unsigned ms = (unsigned)((at - g_arr.prev + 500u) / 1000u);
        g_arr.n++; if (ms > 60u) g_arr.over60++; if (ms > g_arr.max_ms) g_arr.max_ms = ms;
        g_arr.bin[ms < ARR_BINS ? ms : ARR_BINS - 1u]++;
    }
    if (at) g_arr.prev = at;
}
static unsigned arr_pct(unsigned pct)     /* the gap (ms) at percentile pct */
{
    unsigned i, c = 0, want = (g_arr.n * pct + 99u) / 100u;
    if (!want) want = 1;
    for (i = 0; i < ARR_BINS; i++) { c += g_arr.bin[i]; if (c >= want) return i; }
    return ARR_BINS - 1u;
}
static void lat_reset(void)    /* main loop, after each LAT report */
{
    int f;
    memset(&g_lat, 0, sizeof g_lat);
    { uint64_t p = g_arr.prev; memset(&g_arr, 0, sizeof g_arr); g_arr.prev = p; }
    pthread_mutex_lock(&g_latmu);
    f = g_latd.frm_last; memset(&g_latd, 0, sizeof g_latd); g_latd.es_min = 999; g_latd.frm_last = f;
    pthread_mutex_unlock(&g_latmu);
}
/* Asynchronous log ring so logging never blocks the main loop or mutex holders on HDD I/O: lg() appends to a ring
 * buffer and a dedicated lower-priority writer thread flushes it to disk. When the buffer is full, lines are dropped
 * and counted. */
#define LGQ_SZ 0x40000u
static char g_lqb[LGQ_SZ];                /* .bss */
static struct { volatile uint32_t w, r; int run; unsigned long lost, lost_rep; uint32_t wr_max_us, fill_max; pthread_mutex_t mu; }
    g_lq = { 0, 0, 0, 0, 0, 0, 0, PTHREAD_MUTEX_INITIALIZER };
static void lg(const char *f, ...)
{
    struct timespec t; va_list a; double s; char l[1600]; int n, m; uint32_t w, o, k;
    if (!g_log) return;
    clock_gettime(CLOCK_MONOTONIC, &t);
    s = (t.tv_sec - g_t0.tv_sec) + (t.tv_nsec - g_t0.tv_nsec) / 1e9;
    n = snprintf(l, 64, "%9.3f ", s);
    if (n < 0 || n > 63) n = 0;
    va_start(a, f); m = vsnprintf(l + n, sizeof l - (size_t)n - 1, f, a); va_end(a);
    if (m > 0) n += m < (int)sizeof l - n - 1 ? m : (int)sizeof l - n - 2;
    l[n++] = '\n';
    pthread_mutex_lock(&g_lq.mu);
    w = g_lq.w;
    if (!g_lq.run) { if (write(fileno(g_log), l, (size_t)n) < 0) g_lq.lost++; }   /* no writer thread running: write synchronously */
    else if (LGQ_SZ - (w - g_lq.r) < (uint32_t)n) g_lq.lost++;
    else {
        o = w & (LGQ_SZ - 1); k = LGQ_SZ - o; if (k > (uint32_t)n) k = (uint32_t)n;
        memcpy(g_lqb + o, l, k); memcpy(g_lqb, l + k, (uint32_t)n - k);
        __asm__ __volatile__("" ::: "memory");
        g_lq.w = w + (uint32_t)n;
        if (g_lq.w - g_lq.r > g_lq.fill_max) g_lq.fill_max = g_lq.w - g_lq.r;
    }
    pthread_mutex_unlock(&g_lq.mu);
}
static int stop_requested(void) { return access(AAP_STOP, F_OK) == 0; }
#ifndef LOOP_CHECK_US
#define LOOP_CHECK_US 100000u   /* how often the main loop checks the stop file and parent PID (0: every turn) */
#endif
static uint64_t now_us(void)
{ struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return (uint64_t)t.tv_sec*1000000u + t.tv_nsec/1000u; }

/* cicaalive's own CPU accounting, logged with PACE lines. Process CPU uses CLOCK_PROCESS_CPUTIME_ID; each thread
 * records its CPU-time clock at startup (libdspipc's up to 3 channel threads — debug, command, stream — register on
 * their first callback). Slots whose thread has exited with a DSP session are freed and reused by the next session's
 * channel threads. Main loop counts iterations and sleeps. Active only when logging is enabled. */
enum { TH_MAIN, TH_CLK, TH_LOGGER, TH_WRITER, TH_PROBE, TH_IPC0, TH_IPC1, TH_IPC2, TH_N };
static struct {
    pthread_t tid[TH_N]; clockid_t id[TH_N]; volatile int set[TH_N]; uint64_t last[TH_N];
    uint64_t at_last, proc_last; unsigned turns, sleeps;
} g_cpu;
static pthread_mutex_t g_cpumu = PTHREAD_MUTEX_INITIALIZER;   /* the ipc slots */
static uint64_t cpu_ns(clockid_t c, int *ok)
{
    struct timespec t;
    if (clock_gettime(c, &t)) { if (ok) *ok = 0; return 0; }
    if (ok) *ok = 1;
    return (uint64_t)t.tv_sec * 1000000000u + (uint64_t)t.tv_nsec;
}
static int thr_clock(clockid_t *c)      /* the calling thread's CPU-time clock; 0 = taken */
{
#ifdef __QNXNTO__
    int id = ClockId(0, (int)pthread_self());   /* as libcicplay's idle clock (ClockId(1, 1)) */
    if (id == -1) return -1;
    *c = (clockid_t)id;
    return 0;
#else
    return pthread_getcpuclockid(pthread_self(), c);
#endif
}
static void thr_mark(int k)              /* the calling thread is thread k (g_cpumu held for the ipc slots) */
{
    clockid_t c; int ok;
    if (g_cpu.set[k] || thr_clock(&c)) return;
    g_cpu.id[k] = c; g_cpu.tid[k] = pthread_self(); g_cpu.last[k] = cpu_ns(c, &ok);
    __asm__ __volatile__("" ::: "memory");
    g_cpu.set[k] = ok;
}
static void thr_mark_ipc(void)           /* libdspipc's callbacks: a channel thread seen for the first time */
{
    pthread_t me = pthread_self(); int k;
    for (k = TH_IPC0; k <= TH_IPC2; k++) if (g_cpu.set[k] && pthread_equal(g_cpu.tid[k], me)) return;
    pthread_mutex_lock(&g_cpumu);
    for (k = TH_IPC0; k <= TH_IPC2; k++) {
        if (g_cpu.set[k] && pthread_equal(g_cpu.tid[k], me)) break;
        if (!g_cpu.set[k]) { thr_mark(k); break; }
    }
    pthread_mutex_unlock(&g_cpumu);
}
/* The PACE cpu line (main loop, every 5 s; the first call only takes the base). ms of CPU in the span, per thread. */
static void cpu_report(uint64_t now)
{
    uint64_t p, span, t[TH_N]; int k, ok, nipc = 0;
    if (!g_log) return;
    p = cpu_ns(CLOCK_PROCESS_CPUTIME_ID, &ok);
    if (!ok) return;
    for (k = 0; k < TH_N; k++) {
        uint64_t c; int cok;
        t[k] = 0;
        if (!g_cpu.set[k]) continue;
        c = cpu_ns(g_cpu.id[k], &cok);
        if (!cok) { pthread_mutex_lock(&g_cpumu); g_cpu.set[k] = 0; pthread_mutex_unlock(&g_cpumu); continue; }   /* ended */
        t[k] = c >= g_cpu.last[k] ? c - g_cpu.last[k] : 0; g_cpu.last[k] = c;
        if (k >= TH_IPC0) nipc++;
    }
    if (g_cpu.at_last && now > g_cpu.at_last) {
        uint64_t pd = p >= g_cpu.proc_last ? p - g_cpu.proc_last : 0; unsigned pm;
        span = now - g_cpu.at_last; pm = (unsigned)(pd / span);   /* ns per us = per mille */
        lg("PACE cpu %u ms: cicaalive %u ms (%u.%u %%) | thread ms: main %u, clk %u, logger %u, writer %u, probe %u, ipc %u (%d threads) | main loop %u turns, %u sleeps",
           (unsigned)(span / 1000u), (unsigned)(pd / 1000000u), pm / 10u, pm % 10u,
           (unsigned)(t[TH_MAIN] / 1000000u), (unsigned)(t[TH_CLK] / 1000000u), (unsigned)(t[TH_LOGGER] / 1000000u),
           (unsigned)(t[TH_WRITER] / 1000000u), (unsigned)(t[TH_PROBE] / 1000000u),
           (unsigned)((t[TH_IPC0] + t[TH_IPC1] + t[TH_IPC2]) / 1000000u), nipc, g_cpu.turns, g_cpu.sleeps);
    }
    g_cpu.at_last = now; g_cpu.proc_last = p; g_cpu.turns = g_cpu.sleeps = 0;
}

/* Log writer. Single consumer (g_lqw): the writer thread, or the main thread during shutdown. */
static pthread_mutex_t g_lqw = PTHREAD_MUTEX_INITIALIZER;
static volatile int g_lq_quit;
static void lg_drain(void)
{
    pthread_mutex_lock(&g_lqw);
    while (g_log && g_lq.r != g_lq.w) {
        uint32_t r = g_lq.r, n = g_lq.w - r, o = r & (LGQ_SZ - 1); uint64_t t0; ssize_t k;
        if (n > LGQ_SZ - o) n = LGQ_SZ - o;
        if (n > 16384u) n = 16384u;
        __asm__ __volatile__("" ::: "memory");
        t0 = now_us(); k = write(fileno(g_log), g_lqb + o, n); t0 = now_us() - t0;
        if (t0 > g_lq.wr_max_us) g_lq.wr_max_us = (uint32_t)t0;
        g_lq.r = r + (k > 0 ? (uint32_t)k : n);   /* a failed write drops these bytes, as fflush did */
    }
    pthread_mutex_unlock(&g_lqw);
}
static void *lg_thread(void *u) { (void)u; thr_mark(TH_WRITER); while (!g_lq_quit) { lg_drain(); usleep(20000); } return 0; }
/* Start a thread at priority prio (SCHED_RR), falling back to the caller's priority if refused; returns pthread_create's rc. */
static int start_thread_prio(pthread_t *t, void *(*fn)(void *), int prio)
{
    pthread_attr_t a; struct sched_param sp; int rc = -1;
    if (prio > 0) {
        memset(&sp, 0, sizeof sp); sp.sched_priority = prio;
        pthread_attr_init(&a);
        pthread_attr_setinheritsched(&a, PTHREAD_EXPLICIT_SCHED);
        pthread_attr_setschedpolicy(&a, SCHED_RR);
        pthread_attr_setschedparam(&a, &sp);
        rc = pthread_create(t, &a, fn, 0);
        pthread_attr_destroy(&a);
    }
    return rc ? pthread_create(t, 0, fn, 0) : 0;
}

/* ---------------- CarPlay video flow control ----------------
 * Options (all off by default): rtprio=N, vflow=N (KB), vpics=N. See live.inc for the flow-control rules.
 * rtprio sets the scheduling priority of the main loop and libdspipc's three channel threads (on_buf, on_cmd, on_strm;
 * libdspipc passes the priority argument to setprio(), defaulting to 10). HmiMain's threads run at priorities 9..12,
 * so raising rtprio keeps buffer returns and packet dispatch responsive under HMI load. */
static int g_rtprio;
static unsigned g_vflow_arg, g_vpics_arg;
static struct {            /* main loop; reset at every PACE line */
    unsigned cu_asks, cu_jumps, cu_drops, pics_max; uint32_t cu_age_max;
    unsigned vh_f, vh_to; uint32_t vh_f_max, fl_max;                                                      /* video */
    unsigned done_dec, done_shown;   /* pictures counted done when the DSP decoded them vs. when shown first */
} g_pace;
static struct { unsigned n; uint64_t call, dsp, wake; uint32_t call_max, dsp_max, wake_max; } g_snd;       /* packets */
/* Scheduling probe thread at priority 10 sleeping PROBE_NS (10 ms) to distinguish SH4 scheduling stalls from
 * DSP-side delays when a packet takes long: tracks its longest wakeup gap alongside DSP messages received meanwhile.
 * Active only when logging is enabled. */
#define PROBE_NS 10000000L
static volatile uint32_t g_probe_max, g_probe_send;    /* longest gap (us): since the last PACE line, since the last send began */
static volatile unsigned g_cmd_n; static volatile uint64_t g_cmd_at;
static void *probe_thread(void *u)
{
    uint64_t last = now_us(), t; struct timespec ts; (void)u;
    thr_mark(TH_PROBE);
    ts.tv_sec = 0; ts.tv_nsec = PROBE_NS;
    while (!g_lq_quit) {
        nanosleep(&ts, 0);
        t = now_us();
        if (t - last > g_probe_max) g_probe_max = (uint32_t)(t - last);
        if (t - last > g_probe_send) g_probe_send = (uint32_t)(t - last);
        last = t;
    }
    return 0;
}
static volatile uint32_t g_tu_disp; static volatile uint64_t g_tu_at;   /* the last 0xe7 TIME_UPDATE: PTS on display (45 kHz), when */
static volatile uint64_t g_avc_at; static volatile unsigned g_avc_n;   /* last "avc: out" line from the shim (decoded picture) and count */
static uint64_t g_pkt_us = 10000;          /* time of one full packet, moving average (video hold estimate) */

/* ---------------- DSP side ---------------- */
static struct {
    void *h, *dbg, *cmd, *strm; dsp_mem mem; int have_mem;
    pthread_mutex_t mu; pthread_cond_t cv;
    volatile int buf_back, started, stopped, errors, fatal;
    uint32_t mra;
} d = { 0, 0, 0, 0, {-1, 0, 0}, 0, PTHREAD_MUTEX_INITIALIZER, PTHREAD_COND_INITIALIZER };
/* The DSP session ended stuck: a stream buffer not given back, or stream 0x20 not to be had. dev-dspipc keeps the
 * channel and its memory after that (its drain and free fail), so no later session of this boot opens it again until
 * the DSP reboots: cicaalive then exits AAP_EXIT_DSP_STUCK, and the plugin reboots the DSP before the next session. */
static int g_dsp_stuck;

/* DSP callbacks run on libdspipc's own threads (small stack, unknown size
 * semantics; writer_dm642 clamps size to 0xfe). Callback = copy <=256 bytes to a
 * queue + state flags only. No stdio here. Logger thread formats later. */
#define MQ_N 64
#define MQ_SZ 256
static struct { unsigned n, size; uint64_t t; unsigned char b[MQ_SZ]; } mq[MQ_N];   /* t = arrival timestamp (us) */
static volatile unsigned mq_w, mq_r, mq_lost, strm_msgs;
static pthread_mutex_t mqmu = PTHREAD_MUTEX_INITIALIZER;
static volatile int g_quit;
static int on_cmd(void *ch, unsigned size, const unsigned char *m, void *user)
{
    (void)ch;
    unsigned n = size > MQ_SZ ? MQ_SZ : size; uint32_t type = 0, code = 0;
    (void)user;
    if (!m) return -1;
    thr_mark_ipc();
    g_cmd_n++; g_cmd_at = now_us();
    if (n >= 0x14) { memcpy(&type, m + 0x0c, 4); memcpy(&code, m + 0x10, 4); }
    pthread_mutex_lock(&mqmu);
    if (mq_w - mq_r < MQ_N) { unsigned i = mq_w % MQ_N; mq[i].n = n; mq[i].size = size; mq[i].t = now_us(); memcpy(mq[i].b, m, n); mq_w++; }
    else mq_lost++;
    pthread_mutex_unlock(&mqmu);
    if (n > 6 && m[6] == 0xe7) {
        pthread_mutex_lock(&d.mu);
        if (type == 4) d.started = 1;
        if (type == 5) d.stopped = 1;
        /* Every AVP_EVENT_ERROR ends the DSP session; live_session() then opens a fresh
           one. Reopening the DSP session recovers cleanly in ~1 s, whereas attempting an
           in-place header/IDR resync after a stream error can leave the picture frozen. */
        if (type == 3) { d.errors++; d.fatal = 1; (void)code; }
        pthread_cond_broadcast(&d.cv);
        pthread_mutex_unlock(&d.mu);
    }
    return 0;
}
static int on_strm(void *ch, unsigned size, const unsigned char *m, void *u) { (void)ch; (void)size; (void)m; (void)u; thr_mark_ipc(); strm_msgs++; return 0; }
static volatile uint64_t g_buf_at;        /* timestamp of the last buffer return (under d.mu) */
static int on_buf(void *ch, unsigned x, void *u)
{ (void)ch; (void)x; (void)u; thr_mark_ipc(); pthread_mutex_lock(&d.mu); d.buf_back = 1; g_buf_at = now_us(); pthread_cond_broadcast(&d.cv); pthread_mutex_unlock(&d.mu); return 0; }
/* The DSP's A/V clock: g_clk once running, g_clk_us = host time of ref 0. Pictures get PTS = arrival - g_clk_us +
 * vlead once it runs, and PTS 0 beforehand (live.inc). No audio track; the DSP clock starts on video alone. */
static volatile int g_clk;
static volatile uint64_t g_clk_us;
/* The DSP clock block: our DSP shim writes the words that define avSync's ref (base_pts, base_tick, the 1 ms tick,
 * mode, speed) every 20 ms into the RGB mailbox page; libcicplay offers the page in the ring header (pad[0] "CPCK",
 * pad[1] its physical address, pad[2] the stream session). A poll thread maps it read-only and turns each new snapshot
 * into g_clk_us. While it drives the clock (g_cb.drive), the debug-line tracker below only compares (CLKTRK,
 * "block - ref line") and moves nothing. g_clkmu protects every write of g_clk / g_clk_us (poll thread, logger thread,
 * main loop) and the main loop's reads (vclk_update). */
static pthread_mutex_t g_clkmu = PTHREAD_MUTEX_INITIALIZER;
static int g_clkblk = 1;                  /* use the clock block when libcicplay offers it (0 only if its poll thread fails to start) */
#define CB_WN 16                          /* the block's words, +0xa0..+0xdf */
static struct {
    /* poll thread */
    const volatile uint32_t *page; uint32_t phys, offer_session, last_seq, echo; int map_errno, why;
    uint64_t poll_last, map_at;
    int last_rc, after_long; unsigned late_run; uint64_t fast_until; int64_t last_delay, period_us; uint32_t seq_prev;   /* poll pacing state (cb_sleep_us) */
    /* per DSP session (cb_reset), under g_clkmu */
    uint64_t sess_us, idr_us, last_us, nodrive_us;
    unsigned n; uint32_t tick_last, base_pts, base_tick, rebases_dsp, disp_last; int64_t tick64;
    int64_t bmin[8]; uint64_t bid[8];
    int seen_stopped, accepted, frozen, have_base, first_logged, fb_logged, ever_drove;
    volatile int drive;
    uint32_t snap[CB_WN]; uint64_t snap_us;
    struct { unsigned n, torn, busy, refbad, rebases, lv_n, shown, polls, long_n, lost; uint32_t seq0, seq1, lockw_max, aes_min, aes_max, ready_max;
             uint64_t gap_max, gap_sum, frozen_us, poll_max, poll_sum; int64_t vmin, vmax, lv_sum, lv_min, lv_max; } st;
    int64_t off_rep; uint64_t off_rep_at;
} g_cb;
static ring_hdr *g_ring;                  /* set in live() */
static uint64_t g_clk_seen_at;            /* when this process first saw g_clk set in this DSP session */
static void clock_known(uint64_t now);
static void clock_seen_check(void)        /* logger thread: a clock set without a DSP line or block sample is known too */
{
    uint64_t now = now_us();
    if (!g_clk) { g_clk_seen_at = 0; return; }
    if (!g_clk_seen_at) { g_clk_seen_at = now; pthread_mutex_lock(&g_clkmu); clock_known(now); pthread_mutex_unlock(&g_clkmu); }
}

/* Fallback tracker for the DSP's A/V clock via DSP debug lines (used when the clock block is not driving):
 * - What the clock is: avSync's reference clock "ref" (45 kHz), printed as "ref=N" by avSyncUpdateAudClk and
 *   updateVidClk (level 100), "Vid Early"/"Vid Late" (level 80, every displayed frame outside the sync window), and
 *   "Show Vid Late"/"Show Vid no pts" (level 30). Video frames are compared against it, in the same 45 kHz domain as
 *   our prop(14)/prop(15) timestamps.
 * - Not the clock: "EVT_TIME_UPDATE(n)" (and the 0xe7 type 1 kind 1 message, n at offset 20) reports the PTS of the
 *   frame just displayed once video is running, not the live reference clock; using it after video starts would pull
 *   g_clk_us toward stale frame timestamps.
 * - Mapping to host time: every debug line starts "NNN:SSS.mmm:" (DSP monotonic seconds). host = DSP + the smallest
 *   (arrival - DSP time) seen in the session (the least delayed line), allowed to creep up 1 ms/s for clock drift.
 * - Each ref sample gives host time of ref 0: start = host(line) - ref/45 kHz. The first sample locks the clock;
 *   later samples slew g_clk_us toward it (a quarter of the difference, clamped to 50 ms per 100 ms, ignoring deltas
 *   under 10 ms) so timestamps keep following ref if it drifts.
 * - Before the first ref sample: the TIME_START message (time_msg), StartRefClk/AVPipeReady (start = its time) or, for
 *   the initial clock only before any video PTS exists, EVT_TIME_UPDATE (start = its time - n/45 kHz). */
static int64_t g_dsp_off;                     /* host us - DSP us, smallest seen; 0 = none yet (live.inc resets it per session) */
static int64_t g_clk_dsp;                     /* clock start (ref 0) in DSP us, last estimate */
static volatile int g_clk_tu;                 /* the clock start is known from the DSP's lines in this DSP session */
static uint64_t g_clk_tu_at;                  /* live.inc leaves the opening debug level 1 s after this */
static uint64_t g_dsp_off_at;                 /* host us when g_dsp_off was last lowered */
static int64_t g_dsp_wrap, g_dsp_last;        /* DSP seconds field wrap (+1000 s) and the last DSP time seen */
static unsigned g_ref_n;                      /* ref samples this session; 0 = not locked to ref yet */
static uint64_t g_trk_at, g_trk_lg;           /* last correction, last CLKTRK line */
static struct { unsigned n, early, late; int64_t dsum, dmin, dmax, moved, moved_all; int frm0, frm1, emax, lmax; } g_trk;
static int dsp_line_time(const char *txt, int64_t *us)
{
    const char *p = txt; unsigned a, s, ms; char c;
    while (*p && (*p < '0' || *p > '9')) p++;
    if (!*p || sscanf(p, "%u%c%u.%u:", &a, &c, &s, &ms) != 4 || (c != ':' && c != '*') || ms > 999) return 0;
    *us = (int64_t)s * 1000000 + (int64_t)ms * 1000;
    return 1;
}
static int64_t dsp_off_now(uint64_t now) { return g_dsp_off + (int64_t)(now - g_dsp_off_at) / 1000; }
static void clock_set(int64_t host_us, const char *why, unsigned long v)
{
    uint64_t now = now_us();
    if (g_cb.drive) return;                   /* clock block drives the clock; debug lines only compare */
    if (!g_clk) {
        g_clk_us = (uint64_t)host_us; g_clk = 1;
        lg("CLOCK %s(%lu): started %d ms ago -> live PTS", why, v, (int)(((int64_t)now - host_us) / 1000));
        return;
    }
    if (host_us - (int64_t)g_clk_us > 20000 || (int64_t)g_clk_us - host_us > 20000)
        lg("CLOCK moved %d ms (%s %lu)", (int)((host_us - (int64_t)g_clk_us) / 1000), why, v);
    g_clk_us = (uint64_t)host_us;
}
static void clock_known(uint64_t now)
{
    /* live.inc leaves the opening debug level at g_clk_tu_at + 1 s; clamp g_clk_tu_at to at most 2 s after clock start */
    if (g_clk_tu) return;
    g_clk_tu_at = now;
    if (g_clk && g_clk_us + 2000000u < now) g_clk_tu_at = g_clk_us + 2000000u;
    g_clk_tu = 1;
}
static void trk_report(uint64_t now, int force)
{
    if (!g_ref_n || (!force && now - g_trk_lg < 5000000u)) return;
    if (g_trk.n || g_trk.moved)
        lg("CLKTRK %u ref samples: ref start - ours avg %d min %d max %d ms; moved %+d ms (total %+d); vid early %u (max %d ms) late %u (max %d ms) frm %d..%d",
           g_trk.n, g_trk.n ? (int)(g_trk.dsum / g_trk.n / 1000) : 0, (int)(g_trk.dmin / 1000), (int)(g_trk.dmax / 1000),
           (int)(g_trk.moved / 1000), (int)(g_trk.moved_all / 1000), g_trk.early, g_trk.emax, g_trk.late, g_trk.lmax,
           g_trk.frm0, g_trk.frm1);
    g_trk_lg = now;
    g_trk.n = g_trk.early = g_trk.late = 0; g_trk.dsum = g_trk.moved = 0; g_trk.emax = g_trk.lmax = 0; g_trk.frm0 = -1;
}
static void ref_sample(int64_t start, long ref, const char *txt, uint64_t now)
{
    int64_t diff; const char *p; int blk = g_cb.drive;
    g_clk_dsp = start - g_dsp_off;
    if (blk) {                                /* "block - ref line": both are the host time of ref 0 */
        int64_t lv = (int64_t)g_clk_us - start;
        if (!g_cb.st.lv_n || lv < g_cb.st.lv_min) g_cb.st.lv_min = lv;
        if (!g_cb.st.lv_n || lv > g_cb.st.lv_max) g_cb.st.lv_max = lv;
        g_cb.st.lv_n++; g_cb.st.lv_sum += lv;
    }
    if (!g_ref_n++) {
        g_trk_at = g_trk_lg = now; g_trk.moved_all = 0; g_trk.frm0 = -1;
        if (blk) {
            lg("CLOCK first ref line (ref=%ld): the clock block drives the clock, block - line %+d ms", ref,
               (int)(((int64_t)g_clk_us - start) / 1000));
            clock_known(now);
            return;
        }
        if (g_clk) lg("CLOCK locked to ref=%ld (moved %d ms)", ref, (int)((start - (int64_t)g_clk_us) / 1000));
        clock_set(start, "from ref", (unsigned long)ref);
        clock_known(now);
        return;
    }
    diff = start - (int64_t)g_clk_us;
    if (!g_trk.n || diff < g_trk.dmin) g_trk.dmin = diff;
    if (!g_trk.n || diff > g_trk.dmax) g_trk.dmax = diff;
    g_trk.n++; g_trk.dsum += diff;
    if ((p = strstr(txt, "Vid Early")) != 0 || (p = strstr(txt, "Vid Late")) != 0) {   /* "... flds(N),ref=..,frm=F" */
        const char *f = strstr(p, "flds("), *m = strstr(p, "frm="); int ms = f ? (int)(strtol(f + 5, 0, 10) / 45) : 0;
        if (p[4] == 'E') { g_trk.early++; if (ms > g_trk.emax) g_trk.emax = ms; }
        else { g_trk.late++; if (ms > g_trk.lmax) g_trk.lmax = ms; }
        if (m) { int fr = (int)strtol(m + 4, 0, 10); if (g_trk.frm0 < 0) g_trk.frm0 = fr; g_trk.frm1 = fr;
            /* the first line of a picture (frm changes) is when it went on screen: ring -> screen in ms */
            pthread_mutex_lock(&g_latmu);
            if (fr != g_latd.frm_last && f) {
                int lat = g_vofs_ms + (p[4] == 'E' ? -ms : ms);
                g_latd.frm_last = fr;
                if (lat > -1000 && lat < 3000) {   /* not the PTS-0 first picture (seconds late) */
                    if (!g_latd.vshow_n || lat < g_latd.vshow_min) g_latd.vshow_min = lat;
                    if (!g_latd.vshow_n || lat > g_latd.vshow_max) g_latd.vshow_max = lat;
                    g_latd.vshow_n++; g_latd.vshow_sum += lat;
                }
            }
            pthread_mutex_unlock(&g_latmu); }
    }
    if (blk || (diff < 10000 && diff > -10000) || now - g_trk_at < 100000u) return;   /* blk: compare only */
    diff /= 4;
    if (diff > 50000) diff = 50000; else if (diff < -50000) diff = -50000;
    else if (diff > 0 && diff < 2500) diff = 2500; else if (diff < 0 && diff > -2500) diff = -2500;
    g_clk_us = (uint64_t)((int64_t)g_clk_us + diff);
    if (g_clk_tu_at > g_clk_us + 2000000u) g_clk_tu_at = g_clk_us + 2000000u;   /* see clock_known */
    g_trk.moved += diff; g_trk.moved_all += diff; g_trk_at = now;
}
static void clock_from_line(const char *txt, uint64_t arrived)
{
    int64_t dus, off, host; const char *e; unsigned long v = 0; uint64_t now = now_us();
    if (!dsp_line_time(txt, &dus)) return;
    if (!g_dsp_off) {                         /* new DSP session (live.inc zeroes g_dsp_off and g_clk_tu) */
        g_dsp_wrap = 0; g_dsp_last = dus; g_ref_n = 0; memset(&g_trk, 0, sizeof g_trk);
    }
    dus += g_dsp_wrap;
    if (dus + 500000000 < g_dsp_last) { g_dsp_wrap += 1000000000; dus += 1000000000; }   /* SSS wrapped at 1000 s */
    if (dus > g_dsp_last) g_dsp_last = dus;
    off = (int64_t)arrived - dus;
    if (!g_dsp_off || off < dsp_off_now(now)) { g_dsp_off = off; g_dsp_off_at = now; }
    host = dus + dsp_off_now(now);
    if ((e = strstr(txt, "ref=")) != 0 && strstr(txt, "avSync")) {
        char *end; long ref = strtol(e + 4, &end, 10);
        if (end != e + 4 && ref >= 0 && ref < 0x7fffffffL) ref_sample(host - (int64_t)ref * 1000 / 45, ref, txt, now);
        return;
    }
    if (g_ref_n) return;                      /* ref rules once seen */
    if ((e = strstr(txt, "EVT_TIME_UPDATE(")) != 0) {
        if (g_clk) return;                    /* video PTS exist: n may be a frame's PTS, not the clock */
        v = strtoul(e + 16, 0, 10);
    } else if (!strstr(txt, "StartRefClk") && !strstr(txt, "AVPipeReady")) return;
    g_clk_dsp = dus - (int64_t)((uint64_t)v * 1000u / 45u);
    clock_set(g_clk_dsp + dsp_off_now(now), e ? "from EVT_TIME_UPDATE" : "from StartRefClk", v);
    clock_known(now);
}
/* The 0xe7 type 1 message carries the PTS on display (45 kHz at offset 20), ~1/s. Logged when it changes so
   the log shows at any debug level whether new frames reach the display and how late they are against our clock. */
static uint32_t g_tu_last; static uint64_t g_tu_lg;
/* Every debug line starts "SEQ:SSS.mmm:(cpu%)(n/b%/a%)"; a is the DSP's audio ES ring fill (g_aes_fill_pct,
   percent of 128 KB). */
static void dsp_header_stats(const char *txt)
{
    const char *p = strchr(txt, '('); unsigned cpu, n, b, a; int under = strstr(txt, "Audio output underflow") != 0;
    if (!p || sscanf(p, "(%u%%)(%u/%u%%/%u%%)", &cpu, &n, &b, &a) != 4 || a > 100 || cpu > 100) a = cpu = 999;
    pthread_mutex_lock(&g_latmu);
    g_latd.lines++; g_latd.aunderflow += under;
    if (a != 999) {
        if (a < g_latd.es_min) g_latd.es_min = a;
        if (a > g_latd.es_max) g_latd.es_max = a;
        if (cpu > g_latd.cpu_max) g_latd.cpu_max = cpu;
    }
    pthread_mutex_unlock(&g_latmu);
}
static void tu_log(const unsigned char *b, unsigned n, uint64_t t)
{
    uint32_t v; uint64_t now = now_us(); int64_t el;
    if (n < 24) return;
    memcpy(&v, b + 20, 4);
    /* Age of the picture on screen when the message left the DSP (ring arrival -> now, on the DSP clock):
       the ring -> screen latency plus the time it has been on screen so far. */
    if (g_clk && v && t > g_clk_us) {
        int age = (int)((int64_t)(t - g_clk_us) / 1000 - (int64_t)((uint64_t)v * 1000u / 45u / 1000u)) + g_vofs_ms;
        pthread_mutex_lock(&g_latmu);
        if (age > -1000 && age < 3000) { if (!g_latd.tu_n || age > g_latd.tu_max) g_latd.tu_max = age; g_latd.tu_n++; g_latd.tu_sum += age; }
        pthread_mutex_unlock(&g_latmu);
    }
    if (v == g_tu_last || now - g_tu_lg < 500000u) return;
    g_tu_last = v; g_tu_lg = now;
    el = g_clk ? (int64_t)(now - g_clk_us) : 0;
    lg("TU shown pts %u (%d ms) clock %d ms -> %+d ms", (unsigned)v, (int)((uint64_t)v * 1000u / 45u / 1000u),
       (int)(el / 1000), (int)(el / 1000) - (int)((uint64_t)v * 1000u / 45u / 1000u));
}

/* ---------------- DSP clock block (see g_cb) ----------------
 * Layout:
 *   +0x080 host control (libcicplay): "CPCH", version 1, session, enable, period_ms;
 *   +0x0a0 DSP block: "CPCD", seq, tick (1 ms), base_pts (-1 = stopped), base_tick, ref, mode, speed, last audio
 *   PTS, aud_err, audio ES ring %, PTS on display (-1 = unknown), tvo ready count, rebases, session echo, lock wait us.
 * The DSP writes seq = 2k+1 (odd: writing), then the body +0x0a8..+0x0df, then magic + seq = 2k+2 (1, 2 for the first
 * publish of a stream session; libcicplay zeroes magic, seq and the echo at a new session). Read as a seqlock: magic
 * and an even seq, the body, the same seq again.
 * Clock, from avSync_clock_now on the snapshot: off = min over ~2 s of (host us - 1000 x tick), the least delayed
 * sample (the CIC's CLOCK_MONOTONIC has 1 ms steps, so +-1 ms), then the host time of ref 0:
 *   g_clk_us = off + 1000 x base_tick - base_pts x 1000/45   (mode & 0x1080 clear and speed 100)
 *   g_clk_us = off + 1000 x tick      - base_pts x 1000/45   (frozen: ref stands at base_pts, g_clk_us follows host time)
 * The clock start is base_pts going from -1 to a value. A base from before this DSP session (the block outlives
 * cicaalive's DSP sessions) is not taken unless base_pts was -1 in between. */
#define CB_OFFER_MAGIC 0x4b435043u      /* "CPCK" in ring_hdr pad[0] (libcicplay video_dsp.c) */
#define CB_MAGIC       0x44435043u      /* "CPCD" */
#define CB_WORD0       (0xa0u / 4u)     /* the DSP block's first word in the page */
#define CB_PAGE        4096u
enum { CB_W_MAGIC, CB_W_SEQ, CB_W_TICK, CB_W_BASE_PTS, CB_W_BASE_TICK, CB_W_REF, CB_W_MODE, CB_W_SPEED, CB_W_APTS,
       CB_W_AERR, CB_W_AES, CB_W_DISP, CB_W_READY, CB_W_REBASES, CB_W_SESSION, CB_W_LOCKW };
#define CB_FROZEN_BITS 0x1080u          /* avSync mode bits that stand ref still (0x81908794) */
#define CB_POLL_US     1000u
/* The DSP writes the clock block every ~20 ms. Rather than polling continuously at CB_POLL_US, after each new snapshot
 * the poll thread sleeps until CB_EARLY_US before the next write is due (estimated from the sample's host time minus
 * its delay against the least-delayed sample of ~2 s, plus the measured DSP period between consecutive snapshots,
 * defaulting to CB_PERIOD_US), then polls every CB_POLL_US until the snapshot arrives. If CB_LATE_RUN consecutive
 * post-sleep snapshots arrive delayed past CB_LATE_US, the thread falls back to continuous CB_POLL_US polling for
 * CB_FAST_US before resuming phase-aligned sleeps. */
#define CB_PERIOD_US   20000
#define CB_EARLY_US    4000
#define CB_LATE_US     5000
#define CB_LATE_RUN    3u
#define CB_FAST_US     2000000u
#define CB_STALL_US    200000u          /* no new snapshot this long (10 periods): the ref lines drive again */
#define CB_FIRST_US    2000000u         /* no clock from the block this long after the first IDR: fallback, logged */
#define CB_HIGH_US     1000000u         /* not driving this long: debug level >= 80 for the ref lines */
#define CB_BUCKET_US   250000u          /* off = min over 8 buckets of 250 ms */
#define CB_VSLEW_US    20000            /* a step of the clock above this reaches the video PTS slewed (50 ms per 100 ms) */
enum { CBR_NEW, CBR_SAME, CBR_BUSY, CBR_TORN, CBR_NONE, CBR_SESSION };
enum { CBW_OK, CBW_OPTION, CBW_NOT_OFFERED, CBW_MAP, CBW_NO_MAGIC, CBW_SESSION, CBW_STALLED, CBW_STOPPED, CBW_OLD };
static const char *cb_why_name(int w)   /* stable codes, in the log lines */
{
    static const char *const n[] = { "clk.blk.ok", "clk.blk.option_off", "clk.blk.not_offered", "clk.blk.map_failed",
        "clk.blk.no_magic", "clk.blk.session_mismatch", "clk.blk.stalled", "clk.blk.clock_stopped", "clk.blk.old_clock" };
    return w >= 0 && w < (int)(sizeof n / sizeof n[0]) ? n[w] : "clk.blk.unknown";
}
#ifndef __QNXNTO__
/* host tests: the fake mailbox page (weak: a host build without it gets map_failed) */
extern const volatile uint32_t *cb_test_map(uint32_t phys) __attribute__((weak));
#endif
/* One seqlock read of the DSP block b into w. last: the seq already taken; session: the stream session offered. */
static int cb_read(const volatile uint32_t *b, uint32_t last, uint32_t session, uint32_t *w)
{
    uint32_t s1, s2; unsigned i;
    if (b[CB_W_MAGIC] != CB_MAGIC) return CBR_NONE;
    s1 = b[CB_W_SEQ];
    if (s1 & 1u) return CBR_BUSY;
    if (s1 == last) return CBR_SAME;
    for (i = CB_W_TICK; i < CB_WN; i++) w[i] = b[i];
    s2 = b[CB_W_SEQ];
    if (s2 != s1 || b[CB_W_MAGIC] != CB_MAGIC) return CBR_TORN;
    w[CB_W_MAGIC] = CB_MAGIC; w[CB_W_SEQ] = s1;
    return w[CB_W_SESSION] == session ? CBR_NEW : CBR_SESSION;
}
static void cb_off_add(int64_t v, uint64_t host)
{
    uint64_t id = host / CB_BUCKET_US + 1; unsigned i = (unsigned)(id % 8u);
    if (g_cb.bid[i] != id) { g_cb.bid[i] = id; g_cb.bmin[i] = v; } else if (v < g_cb.bmin[i]) g_cb.bmin[i] = v;
}
static int64_t cb_off(uint64_t host)    /* after cb_off_add for this host time */
{
    uint64_t id = host / CB_BUCKET_US + 1; int64_t m = 0; int have = 0; unsigned i;
    for (i = 0; i < 8u; i++)
        if (g_cb.bid[i] && g_cb.bid[i] + 8u > id && (!have || g_cb.bmin[i] < m)) { m = g_cb.bmin[i]; have = 1; }
    return m;
}
static void cb_drive_off(int why, uint64_t now)   /* g_clkmu held */
{
    if (g_cb.drive) {
        g_cb.drive = 0; g_cb.nodrive_us = now;
        lg("CLKBLK stops driving the clock (%s, last snapshot %d ms ago): %s", cb_why_name(why), (int)((now - g_cb.last_us) / 1000),
           g_dbglvl >= 80 ? "the ref lines drive it" : "the ref lines drive it once the debug level is back at 80");
    }
    g_cb.why = why;
}
static void cb_reset(uint64_t now)      /* g_clkmu held: a new DSP session (live_once) */
{
    g_cb.sess_us = now; g_cb.idr_us = 0; g_cb.last_us = 0; g_cb.nodrive_us = now; g_cb.n = 0; g_cb.tick64 = 0;
    memset(g_cb.bid, 0, sizeof g_cb.bid);
    g_cb.seen_stopped = g_cb.accepted = g_cb.frozen = g_cb.have_base = g_cb.first_logged = g_cb.fb_logged = g_cb.ever_drove = 0;
    g_cb.drive = 0; g_cb.snap_us = 0;
    memset(&g_cb.st, 0, sizeof g_cb.st); g_cb.st.aes_min = 999; g_cb.off_rep_at = 0;
    if (g_cb.why == CBW_OK || g_cb.why == CBW_STALLED || g_cb.why == CBW_STOPPED || g_cb.why == CBW_OLD) g_cb.why = CBW_NO_MAGIC;
}
/* A new snapshot w taken at host time host (g_clkmu held). */
static void cb_sample(const uint32_t *w, uint64_t host)
{
    int64_t v, off, bt64, clk, old = (int64_t)g_clk_us; uint32_t bp = w[CB_W_BASE_PTS], dt = 0, ref; int frozen, rebase = 0;
    if (!g_cb.n) g_cb.tick64 = w[CB_W_TICK];
    else {
        uint64_t gap = host - g_cb.last_us;
        dt = w[CB_W_TICK] - g_cb.tick_last;
        if (dt & 0x80000000u) {           /* the DSP's tick went back: a DSP reboot under the same page */
            lg("CLKBLK tick went back %u -> %u: offset estimate restarted", (unsigned)g_cb.tick_last, (unsigned)w[CB_W_TICK]);
            memset(g_cb.bid, 0, sizeof g_cb.bid); g_cb.tick64 = w[CB_W_TICK];
        } else g_cb.tick64 += dt;
        g_cb.st.gap_sum += gap; if (gap > g_cb.st.gap_max) g_cb.st.gap_max = gap;
    }
    g_cb.tick_last = w[CB_W_TICK];
    v = (int64_t)host - 1000 * g_cb.tick64;
    cb_off_add(v, host); off = cb_off(host);
    g_cb.last_delay = v - off;   /* delay after the DSP's write (against the least-delayed sample) */
    if (g_cb.n && w[CB_W_SEQ] - g_cb.seq_prev == 2u && dt >= 5u && dt <= 100u) g_cb.period_us = (int64_t)dt * 1000;   /* measured DSP period */
    g_cb.seq_prev = w[CB_W_SEQ];
    if (!g_cb.st.n) { g_cb.st.vmin = g_cb.st.vmax = v; g_cb.st.seq0 = w[CB_W_SEQ]; }
    if (v < g_cb.st.vmin) g_cb.st.vmin = v;
    if (v > g_cb.st.vmax) g_cb.st.vmax = v;
    g_cb.st.n++; g_cb.st.seq1 = w[CB_W_SEQ];
    if (w[CB_W_LOCKW] > g_cb.st.lockw_max) g_cb.st.lockw_max = w[CB_W_LOCKW];
    if (w[CB_W_AES] < g_cb.st.aes_min) g_cb.st.aes_min = w[CB_W_AES];
    if (w[CB_W_AES] > g_cb.st.aes_max) g_cb.st.aes_max = w[CB_W_AES];
    if (w[CB_W_READY] > g_cb.st.ready_max) g_cb.st.ready_max = w[CB_W_READY];
    if (g_cb.n && w[CB_W_DISP] != g_cb.disp_last && w[CB_W_DISP] != 0xffffffffu) g_cb.st.shown++;
    g_cb.disp_last = w[CB_W_DISP];
    if (!g_cb.first_logged) {
        g_cb.first_logged = 1;
        lg("CLKBLK first: seq %u tick %u base_pts %d base_tick %u ref %d mode 0x%x speed %u apts %u aes %u %% disp %d ready %u rebases %u session %08x lock_wait %u us",
           (unsigned)w[CB_W_SEQ], (unsigned)w[CB_W_TICK], (int)bp, (unsigned)w[CB_W_BASE_TICK], (int)w[CB_W_REF],
           (unsigned)w[CB_W_MODE], (unsigned)w[CB_W_SPEED], (unsigned)w[CB_W_APTS], (unsigned)w[CB_W_AES], (int)w[CB_W_DISP],
           (unsigned)w[CB_W_READY], (unsigned)w[CB_W_REBASES], (unsigned)w[CB_W_SESSION], (unsigned)w[CB_W_LOCKW]);
    } else if (w[CB_W_REBASES] != g_cb.rebases_dsp && g_cb.rebases_dsp < 5)   /* log only the first few; avSync can rebase frequently */
        lg("CLKBLK the DSP counts a rebase: %u -> %u", (unsigned)g_cb.rebases_dsp, (unsigned)w[CB_W_REBASES]);
    g_cb.rebases_dsp = w[CB_W_REBASES];
    memcpy(g_cb.snap, w, sizeof g_cb.snap); g_cb.snap_us = host;
    if (g_cb.frozen && g_cb.n) g_cb.st.frozen_us += host - g_cb.last_us;
    g_cb.last_us = host; g_cb.n++;
    frozen = (w[CB_W_MODE] & CB_FROZEN_BITS) || w[CB_W_SPEED] != 100;
    if (bp == 0xffffffffu) {              /* clock stopped */
        g_cb.seen_stopped = 1;
        if (g_cb.accepted) lg("CLKBLK clock stopped (base_pts -1): the clock stays where it is");
        g_cb.accepted = g_cb.have_base = 0; g_cb.frozen = frozen;
        cb_drive_off(CBW_STOPPED, host);
        return;
    }
    dt = w[CB_W_TICK] - w[CB_W_BASE_TICK];
    if (dt & 0x80000000u) dt = 0;         /* a base after the tick: not expected, taken as now */
    bt64 = g_cb.tick64 - (int64_t)dt;
    if (!g_cb.accepted) {
        if (frozen || (!g_cb.seen_stopped && off + 1000 * bt64 < (int64_t)g_cb.sess_us)) {
            if (g_cb.why != CBW_OLD) lg("CLKBLK base_pts %u from %d ms before this DSP session%s: not taken until the clock restarts",
                                       (unsigned)bp, (int)(((int64_t)g_cb.sess_us - off - 1000 * bt64) / 1000), frozen ? " (frozen)" : "");
            g_cb.frozen = frozen;
            cb_drive_off(CBW_OLD, host);
            return;
        }
        g_cb.accepted = 1;
        lg("CLKBLK clock start: base_pts %u (%u ms) at tick %u, %d ms ago%s", (unsigned)bp, (unsigned)(bp / 45u),
           (unsigned)w[CB_W_BASE_TICK], (int)(((int64_t)host - off - 1000 * bt64) / 1000),
           g_cb.seen_stopped ? " (after base_pts -1)" : " (based after this DSP session's start)");
    }
    ref = frozen ? bp : bp + 45u * dt;    /* avSync_clock_now on the same snapshot */
    if (ref != w[CB_W_REF] && g_cb.st.refbad++ < 3)
        lg("CLKBLK ref check: block ref %u, from its base %u (mode 0x%x speed %u)", (unsigned)w[CB_W_REF], (unsigned)ref,
           (unsigned)w[CB_W_MODE], (unsigned)w[CB_W_SPEED]);
    clk = (frozen ? off + 1000 * g_cb.tick64 : off + 1000 * bt64) - (int64_t)((uint64_t)bp * 1000u / 45u);
    if (g_cb.have_base && !frozen && !g_cb.frozen && (bp != g_cb.base_pts || w[CB_W_BASE_TICK] != g_cb.base_tick)) {
        rebase = 1; g_cb.st.rebases++;
        if (g_cb.st.rebases <= 3 || clk - old > 10000 || old - clk > 10000)   /* throttle log volume (all rebases are still counted) */
        lg("CLKBLK rebase: base_pts %u -> %u, base_tick %u -> %u: clock %+d ms", (unsigned)g_cb.base_pts, (unsigned)bp,
           (unsigned)g_cb.base_tick, (unsigned)w[CB_W_BASE_TICK], (int)((clk - old) / 1000));
    }
    if (frozen != g_cb.frozen && g_cb.have_base)
        lg("CLKBLK %s: mode 0x%x speed %u ref %u", frozen ? "frozen (ref stands)" : "running again", (unsigned)w[CB_W_MODE],
           (unsigned)w[CB_W_SPEED], (unsigned)w[CB_W_REF]);
    g_cb.frozen = frozen; g_cb.base_pts = bp; g_cb.base_tick = w[CB_W_BASE_TICK]; g_cb.have_base = 1;
    if (!g_cb.drive) {
        lg("CLKBLK drives the clock%s (%+d ms against the clock before)", g_cb.ever_drove ? " again" : "",
           g_clk ? (int)((clk - old) / 1000) : 0);
        g_cb.drive = 1; g_cb.ever_drove = 1; g_cb.why = CBW_OK;
    } else if (!rebase && !frozen && (clk - old > 20000 || old - clk > 20000))
        lg("CLKBLK clock moved %+d ms (offset estimate)", (int)((clk - old) / 1000));
    if (!g_clk) { g_clk = 1; lg("CLOCK from the clock block: started %d ms ago -> live PTS", (int)(((int64_t)host - clk) / 1000)); }
    g_clk_us = (uint64_t)clk;
    clock_known(host);
}
static void cb_map(uint32_t phys)       /* g_clkmu held */
{
    void *p;
    if (g_cb.page) {
#ifdef __QNXNTO__
        munmap((void *)g_cb.page, CB_PAGE);
#endif
        g_cb.page = 0;
    }
    g_cb.phys = phys; g_cb.last_seq = 0;
#ifdef __QNXNTO__
    p = mmap_device_memory(0, CB_PAGE, PROT_READ | PROT_NOCACHE, 0, (uint64_t)phys);
#else
    p = cb_test_map ? (void *)cb_test_map(phys) : 0; if (!p) { p = MAP_FAILED; errno = EPERM; }
#endif
    if (p == MAP_FAILED) {
        g_cb.map_errno = errno;
        lg("clk.blk.map_failed: mmap_device_memory(phys 0x%08x, read-only, uncached) errno %d (euid %d): no clock block, the ref lines drive the clock",
           (unsigned)phys, g_cb.map_errno, (int)geteuid());
        return;
    }
    g_cb.map_errno = 0; g_cb.page = (const volatile uint32_t *)p;
    lg("CLKBLK mailbox page phys 0x%08x mapped read-only uncached at %p (euid %d)", (unsigned)phys, p, (int)geteuid());
}
/* One poll (g_clkmu held): the ring's offer, the page, a new snapshot; the stall and first-IDR checks. */
static void cb_poll_once(uint64_t now)
{
    ring_hdr *r = g_ring; uint32_t w[CB_WN]; int rc = CBR_NONE, k, why = CBW_NOT_OFFERED;
    if (g_cb.poll_last) {
        uint64_t d = now - g_cb.poll_last;
        g_cb.st.polls++; g_cb.st.poll_sum += d; if (d > g_cb.st.poll_max) g_cb.st.poll_max = d;
    }
    g_cb.poll_last = now;
    if (r) {
        const volatile uint32_t *pad = (const volatile uint32_t *)r->pad;
        uint32_t m = pad[0], phys = pad[1], sess = pad[2];
        if (m == CB_OFFER_MAGIC && phys) {
            if (phys != g_cb.phys) cb_map(phys);
            why = CBW_MAP;
            if (g_cb.page) {
                if (sess != g_cb.offer_session) {
                    g_cb.offer_session = sess; g_cb.last_seq = 0;
                    lg("CLKBLK stream session %08x offered (mailbox phys 0x%08x)", (unsigned)sess, (unsigned)phys);
                }
                for (k = 0; k < 3; k++) {
                    rc = cb_read(g_cb.page + CB_WORD0, g_cb.last_seq, sess, w);
                    if (rc == CBR_BUSY) g_cb.st.busy++; else if (rc == CBR_TORN) g_cb.st.torn++; else break;
                }
                why = rc == CBR_SESSION ? CBW_SESSION : rc == CBR_NONE ? CBW_NO_MAGIC : CBW_OK;
                if (rc == CBR_SESSION) g_cb.echo = w[CB_W_SESSION];
                if (rc == CBR_NEW) { g_cb.last_seq = w[CB_W_SEQ]; cb_sample(w, now); }
            }
        }
    }
    g_cb.last_rc = rc;
    if (!g_cb.drive && why != CBW_OK) g_cb.why = why;
    if (g_cb.drive && now - g_cb.last_us > CB_STALL_US) cb_drive_off(CBW_STALLED, now);
    if (!g_cb.ever_drove && g_cb.idr_us && !g_cb.fb_logged && now - g_cb.idr_us > CB_FIRST_US) {
        g_cb.fb_logged = 1;
        lg("CLKBLK fallback: no clock from the block %u ms after the first IDR (%s; map errno %d, session offered %08x, DSP echo %08x, %u snapshots): the ref lines drive the clock at debug level >= 80",
           (unsigned)((now - g_cb.idr_us) / 1000), cb_why_name(g_cb.why), g_cb.map_errno, (unsigned)g_cb.offer_session,
           (unsigned)g_cb.echo, g_cb.n);
    }
}
/* How long the poll thread sleeps after cb_poll_once(now) (g_clkmu held) */
static unsigned cb_sleep_us(uint64_t now)
{
    if (g_cb.last_rc != CBR_NEW) return CB_POLL_US;
    if (g_cb.after_long) {                /* the first snapshot after a long sleep: was the sleep too long? */
        g_cb.after_long = 0;
        if (g_cb.last_delay <= CB_LATE_US) g_cb.late_run = 0;
        else if (++g_cb.late_run >= CB_LATE_RUN) { g_cb.late_run = 0; g_cb.fast_until = now + CB_FAST_US; g_cb.st.lost++; }
    }
    if (now >= g_cb.fast_until) {
        int64_t per = g_cb.period_us ? g_cb.period_us : CB_PERIOD_US;
        int64_t s = (int64_t)g_cb.last_us - g_cb.last_delay + per - CB_EARLY_US - (int64_t)now;
        if (s > per) s = per;
        if (s > (int64_t)CB_POLL_US) { g_cb.after_long = 1; g_cb.st.long_n++; return (unsigned)s; }
    }
    return CB_POLL_US;
}
static void *cb_thread(void *u)
{
    struct timespec ts; unsigned us; (void)u;
    thr_mark(TH_CLK);
    while (!g_quit) {
        pthread_mutex_lock(&g_clkmu); { uint64_t now = now_us(); cb_poll_once(now); us = cb_sleep_us(now); } pthread_mutex_unlock(&g_clkmu);
        ts.tv_sec = 0; ts.tv_nsec = (long)us * 1000;
        nanosleep(&ts, 0);
    }
    return 0;
}
/* Start the clock block poll thread one priority above the main loop so snapshots are read promptly
 * even when the main loop is blocked on IPC or scheduling. */
static void cb_start(void)
{
    pthread_t t; pthread_attr_t a; struct sched_param sp; int pol = 0, rc, prio = -1, mine = -1;
    rc = pthread_getschedparam(pthread_self(), &pol, &sp);
    if (!rc) {
        mine = sp.sched_priority; sp.sched_priority++; prio = sp.sched_priority;
        pthread_attr_init(&a);
        pthread_attr_setinheritsched(&a, PTHREAD_EXPLICIT_SCHED);
        pthread_attr_setschedpolicy(&a, pol);
        pthread_attr_setschedparam(&a, &sp);
        rc = pthread_create(&t, &a, cb_thread, 0);
        pthread_attr_destroy(&a);
    }
    if (rc) {
        lg("clk.blk.thread_priority: priority %d not set (rc %d): the poll thread runs at the main loop's", prio, rc);
        prio = mine;
        rc = pthread_create(&t, 0, cb_thread, 0);
    }
    if (rc) {
        lg("clk.blk.thread: not started (rc %d): no clock block, the ref lines drive the clock", rc);
        g_clkblk = 0;
        return;
    }
    lg("CLKBLK poll thread every %u ms at priority %d (main loop %d), after a snapshot asleep until %d ms before the next is due: the clock comes from the DSP clock block while it is valid, ref lines are compared",
       CB_POLL_US / 1000u, prio, mine, CB_EARLY_US / 1000);
}
static int dbg_burst_on(void) { return g_burst_p && g_burst_d && g_dbglvl < 80u; }
static int dbg_burst(uint64_t now)        /* inside a level-80 burst (dbgburst=P/D) */
{
    return dbg_burst_on() && (unsigned)(now / 1000000u % g_burst_p) >= g_burst_p - g_burst_d;
}
static int cb_level_ok(uint64_t now)     /* the block drives (or did less than CB_HIGH_US ago): dbglvl will do */
{
    int ok;
    pthread_mutex_lock(&g_clkmu);
    ok = g_cb.drive || (g_cb.ever_drove && now - g_cb.nodrive_us < CB_HIGH_US);
    pthread_mutex_unlock(&g_clkmu);
    return ok;
}
static unsigned cb_want_level(uint64_t now)   /* main loop: the DSP debug level the clock source needs */
{
    unsigned hi = g_dbglvl < 80u ? 80u : g_dbglvl;
    if (!g_clkblk) return g_dbglvl;
    return cb_level_ok(now) ? (dbg_burst(now) ? hi : g_dbglvl) : hi;
}
/* Main loop: the clock used to stamp video PTS. Follows g_clk_us; steps larger than 20 ms while the clock block
 * drives (a rebase) are slewed at 50 ms per 100 ms so pictures are not abruptly shifted early or late. When the
 * ref lines drive the clock (which already slew), g_clk_us is used directly. */
static uint64_t g_vclk_us, g_vclk_at; static unsigned g_vslews;
static uint64_t vclk_update(uint64_t now)
{
    uint64_t c; int drive, clk; int64_t d, step;
    pthread_mutex_lock(&g_clkmu); c = g_clk_us; drive = g_cb.drive; clk = g_clk; pthread_mutex_unlock(&g_clkmu);
    if (!clk) { g_vclk_us = 0; g_vclk_at = now; return 0; }
    d = (int64_t)(c - g_vclk_us);
    if (!g_vclk_us || !drive || (d <= CB_VSLEW_US && d >= -CB_VSLEW_US)) g_vclk_us = c;
    else {
        step = (int64_t)(now - g_vclk_at) / 2; if (step < 1000) step = 1000;
        if (step >= (d < 0 ? -d : d)) g_vclk_us = c; else g_vclk_us = (uint64_t)((int64_t)g_vclk_us + (d < 0 ? -step : step));
        g_vslews++;
    }
    g_vclk_at = now;
    return g_vclk_us;
}
static void cb_report(uint64_t now)   /* main loop, every 5 s */
{
    int64_t off; unsigned missed, n;
    pthread_mutex_lock(&g_clkmu);
    n = g_cb.st.n;
    off = n ? cb_off(g_cb.last_us) : 0;
    missed = n && g_cb.st.seq1 > g_cb.st.seq0 ? (g_cb.st.seq1 - g_cb.st.seq0) / 2u + 1u - n : 0;
    if (n || g_cb.st.polls) {
        int ppm = 0;
        if (n && g_cb.off_rep_at && g_cb.last_us > g_cb.off_rep_at)
            ppm = (int)((off - g_cb.off_rep) * 1000000 / (int64_t)(g_cb.last_us - g_cb.off_rep_at));
        lg("CLKBLK %u snapshots (seq %u..%u, %u missed), period avg %u max %u ms, off spread %d ms, drift %+d ppm; block - ref line avg %d min %d max %d ms (%u lines); rebases %u (DSP count %u), frozen %u ms, lock_wait max %u us, torn %u busy %u, ref check bad %u; ES ring %u..%u %%, tvo ready max %u, pictures shown %u; video slews %u; poll avg %u max %u ms (%u, %u long sleeps, %u phase lost); clock from %s",
           n, (unsigned)g_cb.st.seq0, (unsigned)g_cb.st.seq1, missed,
           n > 1 ? (unsigned)(g_cb.st.gap_sum / (n - 1) / 1000u) : 0, (unsigned)(g_cb.st.gap_max / 1000u),
           n ? (int)((g_cb.st.vmax - g_cb.st.vmin) / 1000) : 0, ppm,
           g_cb.st.lv_n ? (int)(g_cb.st.lv_sum / (int64_t)g_cb.st.lv_n / 1000) : 0, (int)(g_cb.st.lv_min / 1000),
           (int)(g_cb.st.lv_max / 1000), g_cb.st.lv_n, g_cb.st.rebases, (unsigned)g_cb.rebases_dsp,
           (unsigned)(g_cb.st.frozen_us / 1000u), (unsigned)g_cb.st.lockw_max, g_cb.st.torn, g_cb.st.busy, g_cb.st.refbad,
           g_cb.st.aes_min == 999 ? 0 : (unsigned)g_cb.st.aes_min, (unsigned)g_cb.st.aes_max, (unsigned)g_cb.st.ready_max,
           g_cb.st.shown, g_vslews, g_cb.st.polls ? (unsigned)(g_cb.st.poll_sum / g_cb.st.polls / 1000u) : 0,
           (unsigned)(g_cb.st.poll_max / 1000u), g_cb.st.polls, g_cb.st.long_n, g_cb.st.lost, g_cb.drive ? "the block" : cb_why_name(g_cb.why));
    }
    if (n) { g_cb.off_rep = off; g_cb.off_rep_at = g_cb.last_us; }
    memset(&g_cb.st, 0, sizeof g_cb.st); g_cb.st.aes_min = 999;
    pthread_mutex_unlock(&g_clkmu);
    g_vslews = 0;
    (void)now;
}
static void cb_first_idr(uint64_t now) { pthread_mutex_lock(&g_clkmu); if (!g_cb.idr_us) g_cb.idr_us = now; pthread_mutex_unlock(&g_clkmu); }
/* 0xe7 type 1 carries a kind at +24 (status_send_time_msg 0x81f0c8a8): 1 TIME_UPDATE (PTS on display),
 * 2 TIME_START (the A/V clock starts at this base: the clock until the clock block or a ref line has it), 4 TIME_CHANGE
 * (new clock base). */
static void time_msg(const unsigned char *b, unsigned n, uint64_t t)
{
    uint32_t kind = 1, v = 0;
    if (n >= 28) memcpy(&kind, b + 24, 4);
    if (n >= 24) memcpy(&v, b + 20, 4);
    if (kind == 1 && n >= 24) { g_tu_disp = v; g_tu_at = t; }   /* video flow control */
    if (kind == 1) { tu_log(b, n, t); return; }
    if (kind == 2 || kind == 4) {
        uint32_t bp; int have;
        pthread_mutex_lock(&g_clkmu); bp = g_cb.base_pts; have = g_cb.have_base; pthread_mutex_unlock(&g_clkmu);
        if (have) lg("DSP %s base=%u (%u ms); clock block base_pts %u", kind == 2 ? "TIME_START" : "TIME_CHANGE",
                     (unsigned)v, (unsigned)(v / 45u), (unsigned)bp);
        else lg("DSP %s base=%u (%u ms); clock block: no base", kind == 2 ? "TIME_START" : "TIME_CHANGE",
                (unsigned)v, (unsigned)(v / 45u));
        if (kind == 2 && n >= 24) {
            pthread_mutex_lock(&g_clkmu);
            if (!g_clk) clock_set((int64_t)t - (int64_t)((uint64_t)v * 1000u / 45u), "from TIME_START", v);
            pthread_mutex_unlock(&g_clkmu);
        }
        return;
    }
    lg("DSP time message kind %u value %u (unknown kind, not used)", (unsigned)kind, (unsigned)v);
}
/* Cross-check cicaalive's tracked position in the DSP's 1 MiB video ES ring (g_vpos) against the DSP's
 * "avSyncSetVideoFramePTS: Non I frame has PTS .., frm_start=<address>" lines (emitted at level >= 80).
 * The pre-wrap PAD lands cleanly on the 1 MiB boundary only if g_vpos stays exact. Three consecutive lines
 * matching none of the last VB_N expected starts trigger vbuf.warn.offset once per DSP session. */
#define VB_N 64u
#define VBUF_DSP_BASE 0x816d7080u    /* video ES ring base in DSP memory (vesAssemble {base, size 0x100000}, same on 2356132 and 2363004) */
static struct { pthread_mutex_t mu; uint32_t off[VB_N]; unsigned w, ok, bad, run, warned; } g_vb = { PTHREAD_MUTEX_INITIALIZER, {0}, 0, 0, 0, 0, 0 };
static void vbuf_reset(void) { pthread_mutex_lock(&g_vb.mu); g_vb.w = g_vb.ok = g_vb.bad = g_vb.run = g_vb.warned = 0; pthread_mutex_unlock(&g_vb.mu); }
static void vbuf_expect(uint32_t vpos)      /* main loop: the next picture's first byte goes to the ring at vpos */
{
    pthread_mutex_lock(&g_vb.mu); g_vb.off[g_vb.w % VB_N] = vpos & 0xfffffu; g_vb.w++; pthread_mutex_unlock(&g_vb.mu);
}
static void vbuf_frm_start(uint32_t addr)   /* logger thread */
{
    uint32_t off = addr - VBUF_DSP_BASE, newest; unsigned i, n; int hit = 0, warn = 0;
    pthread_mutex_lock(&g_vb.mu);
    if (!g_vb.w) { pthread_mutex_unlock(&g_vb.mu); return; }   /* a line of the DSP session before: nothing sent yet */
    n = g_vb.w < VB_N ? g_vb.w : VB_N;
    for (i = 0; i < n && !hit; i++) hit = g_vb.off[(g_vb.w - 1u - i) % VB_N] == off;
    newest = g_vb.off[(g_vb.w - 1u) % VB_N];
    if (hit) { g_vb.ok++; g_vb.run = 0; }
    else { g_vb.bad++; if (++g_vb.run >= 3u && !g_vb.warned) { g_vb.warned = 1; warn = 1; } }
    pthread_mutex_unlock(&g_vb.mu);
    if (warn)
        lg("vbuf.warn.offset: WARNING the DSP's picture at ES ring offset %u (frm_start=%08x) is not where cicaalive counted any of its last %u pictures (newest %u): the 1 MiB ring count (g_vpos) is off, so the PAD before the wrap does not end on the boundary and the DSP may read a NAL length wrongly there",
           (unsigned)off, (unsigned)addr, n, (unsigned)newest);
}
static void mq_drain(void)
{
    for (;;) {
        unsigned char b[MQ_SZ]; unsigned n, size, i, k = 0; char txt[MQ_SZ + 1]; uint32_t type = 0, code = 0; uint64_t t;
        pthread_mutex_lock(&mqmu);
        if (mq_r == mq_w) { pthread_mutex_unlock(&mqmu); break; }
        i = mq_r % MQ_N; n = mq[i].n; size = mq[i].size; t = mq[i].t; memcpy(b, mq[i].b, n); mq_r++;
        pthread_mutex_unlock(&mqmu);
        if (n >= 0x14) { memcpy(&type, b + 0x0c, 4); memcpy(&code, b + 0x10, 4); }
        for (i = 0x10; i < n; i++)
            if (b[i] >= 32 && b[i] < 127) txt[k++] = (char)b[i]; else if (k && txt[k-1] != ' ') txt[k++] = ' ';
        txt[k] = 0;
        pthread_mutex_lock(&g_clkmu);   /* the poll thread writes the clock too */
        if (!g_clk && (strstr(txt, "StartRefClk") || strstr(txt, "AVPipeReady"))) {
            g_clk_us = now_us(); g_clk = 1; lg("CLOCK STARTED (DSP pipe ready) -> live PTS");
        }
        clock_from_line(txt, t);   /* refine clock start in DSP time */
        pthread_mutex_unlock(&g_clkmu);
        if (strstr(txt, "avc: out")) { g_avc_at = t; g_avc_n++; }   /* "avc: out N ..." and "avc: output WxH ..." */
        { const char *fs = strstr(txt, "frm_start="); if (fs) vbuf_frm_start((uint32_t)strtoul(fs + 10, 0, 16)); }
        if (type != 1 && k > 3) dsp_header_stats(txt);
        if (n > 6 && b[6] == 0xe7 && type == 1) time_msg(b, n, t);   /* dispatch by kind (+24) */
        if (n > 6 && b[6] == 0xe7 && type == 3) lg("DSP AVP_EVENT_ERROR code=%u", (unsigned)code);
        else if (n > 6 && b[6] == 0xe7 && type == 4) lg("DSP AVP_EVENT_STARTED");
        else if (n > 6 && b[6] == 0xe7 && type == 5) lg("DSP AVP_EVENT_STOPPED");
        else if (type == 1) ;          /* DSP progress messages (~20/s, binary payload): not logged */
        else if (k > 3) lg("DSP(%02x/%u size=%u) %s", n > 6 ? b[6] : 0, (unsigned)type, size, txt);
        else lg("DSP msg id=0x%02x type=%u size=%u", n > 6 ? b[6] : 0, (unsigned)type, size);
    }
    if (mq_lost) { lg("DSP msgs lost=%u", (unsigned)mq_lost); mq_lost = 0; }
}
static void *logger(void *u) { (void)u; thr_mark(TH_LOGGER); while (!g_quit) { mq_drain(); clock_seen_check(); trk_report(now_us(), 0); usleep(50000); } mq_drain(); trk_report(now_us(), 1); return 0; }
/* SIGSEGV/SIGBUS: async-safe line with fault address, then exit 139. */
static int g_logfd = -1;
static void hexw(char *o, unsigned v) { int i; for (i = 7; i >= 0; i--) { o[i] = "0123456789abcdef"[v & 15]; v >>= 4; } }
static void on_fault(int sig, siginfo_t *si, void *ctx)
{
    char b[64] = "CRASH sig=00 addr=0x00000000 pc?\n"; (void)ctx;
    b[10] = (char)('0' + sig / 10); b[11] = (char)('0' + sig % 10);
    hexw(b + 20, si ? (unsigned)si->si_addr : 0);
    if (g_logfd >= 0) {   /* flush any lines still in the log ring first (write() only) */
        uint32_t r = g_lq.r, n = g_lq.w - r, o = r & (LGQ_SZ - 1), k = n < LGQ_SZ - o ? n : LGQ_SZ - o;
        if (n <= LGQ_SZ) { write(g_logfd, g_lqb + o, k); write(g_logfd, g_lqb, n - k); }
        write(g_logfd, b, 33);
    }
    _exit(139);
}

/* 128-byte command block, checksum = sum of words over header+payload (4-aligned) */
static int send_cmd(const char *name, unsigned id, const void *payload, unsigned len)
{
    uint32_t b[32]; unsigned char *c = (unsigned char *)b; unsigned al = (len + 3) & ~3u, i; uint32_t sum = 0; int rc;
    memset(b, 0, sizeof b);
    c[2] = 0xff; c[3] = 0xff; c[4] = 0xad; c[6] = (unsigned char)id; c[7] = (unsigned char)(id >> 8);
    c[8] = 2; c[10] = (unsigned char)len; c[11] = (unsigned char)(len >> 8);
    if (len) memcpy(c + 12, payload, len);
    for (i = 0; i < (al + 12) / 4; i++) sum += b[i];
    memcpy(c + 12 + al, &sum, 4);
    rc = dspipc_sendmessage(d.cmd, al + 0x10, b);
    lg("CMD %s id=0x%x len=%u rc=%d", name, id, len, rc);
    return rc;
}
static int cmd_u32(const char *name, unsigned id, uint32_t v) { return send_cmd(name, id, &v, 4); }

static int dsp_open(void)
{
    int rc; unsigned char lvl[4] = {(unsigned char)(g_vo_noclock ? DBG_OPEN_RETRY : g_dbglvl), DBG_OPT, 0, 0};
    rc = dspipc_create("/dev/dspipc/dm642.0/", &d.h); lg("dspipc_create rc=%d h=%p", rc, d.h); if (rc) return -1;
    rc = dspipc_alloc(d.h, 0x840c, &d.mem); lg("dspipc_alloc rc=%d ptr=%p id=%d", rc, (void *)d.mem.ptr, d.mem.id); if (rc) return -1;
    d.have_mem = 1; memset(d.mem.ptr, 0xff, 0x840c);
    rc = dspipc_opencommandchannel_prio(d.h, 0x15, on_cmd, &d, &d.dbg, g_rtprio ? g_rtprio : 10); lg("open dbg 0x15 rc=%d", rc);
    rc = dspipc_opencommandchannel_prio(d.h, 0x14, on_cmd, &d, &d.cmd, g_rtprio ? g_rtprio : 10); lg("open cmd 0x14 rc=%d", rc); if (rc) return -1;
    { int t; for (t = 0; t < 20; t++) {   /* retry while a previous session still releases stream 0x20 */
        rc = dspipc_openstreamchannel_prio(d.h, 0x20, on_strm, on_buf, &d, &d.strm, g_rtprio ? g_rtprio : 10); lg("open stream 0x20 rc=%d try=%d", rc, t);
        if (!rc) break; d.strm = 0; usleep(250000); } }
    if (rc) { g_dsp_stuck = 1; lg("dsp.stuck.stream_held: stream 0x20 still held after 20 tries (rc %d): only a DSP reboot frees it", rc); return -1; }
    send_cmd("SetDbgLvl", 0x82, lvl, 4);
    send_cmd("GetBinInfo", 0x80, 0, 0);
    return 0;
}
static int dsp_start(void)
{
    struct timespec t;
    cmd_u32("MuteRampUp", 0xa2, 0x40000);
    cmd_u32("MuteRampDown", 0xa3, 10);
    cmd_u32("MuteTrigger", 0xa4, 0);
    send_cmd("Start", 0xe1, 0, 0);
    clock_gettime(CLOCK_REALTIME, &t); t.tv_sec += 2;
    pthread_mutex_lock(&d.mu);
    while (!d.started) if (pthread_cond_timedwait(&d.cv, &d.mu, &t)) break;
    pthread_mutex_unlock(&d.mu);
    lg("START wait started=%d", d.started);
    cmd_u32("SetPlaySpeed", 0xed, 100);
    send_cmd("Resume", 0xe8, 0, 0);
    return 0;
}
static void dsp_close(void)
{
    if (d.cmd) { send_cmd("Stop", 0xe2, 0, 0); usleep(300000); if (d.strm) dspipc_drain(d.strm); }
    if (d.strm) dspipc_closechannel(d.strm);
    if (d.cmd) dspipc_closechannel(d.cmd);
    if (d.dbg) dspipc_closechannel(d.dbg);
    if (d.have_mem) dspipc_free(d.h, &d.mem);
    if (d.h) dspipc_destroy(&d.h);
    d.h = d.dbg = d.cmd = d.strm = 0; d.have_mem = 0;
    lg("DSP closed");
}

/* ---------------- packet builder (MmInp* layout) ---------------- */
static struct { uint32_t dlen, n; } pk;
static unsigned char *P(void) { return d.mem.ptr; }
static void pkt_reset(void)
{
    unsigned char *p = P();
    memset(p, 0xff, PKT);
    memcpy(p, "MPEG", 4);
    memset(p + 0x8000, 0, 0x24);
    pk.dlen = pk.n = 0;
}
static int pkt_flush(void)
{
    unsigned char *p = P(); uint32_t v; struct { uint32_t n, flags; struct { uint32_t size, off; int id; } r[8]; } desc;
    struct timespec t; int rc, ok; uint64_t t0, t1, t2, tb; unsigned cn;   /* packet timing breakdown */
    if (!pk.n) return 0;
    v = pk.dlen; memcpy(p + 4, &v, 4);
    v = ENT_MAX; memcpy(p + 0x800c, &v, 4);
    memcpy(p + 0x8010, &pk.n, 4);
    v = ++d.mra; memcpy(p + 0x8014, &v, 4);
    memset(&desc, 0, sizeof desc);
    desc.n = 2; desc.flags = 1;
    desc.r[0].size = 0x8000; desc.r[0].off = 0; desc.r[0].id = d.mem.id;
    desc.r[1].size = 0x400;  desc.r[1].off = 0x8000; desc.r[1].id = d.mem.id;
    pthread_mutex_lock(&d.mu); d.buf_back = 0; pthread_mutex_unlock(&d.mu);
    t0 = now_us(); cn = g_cmd_n; g_probe_send = 0;
    rc = dspipc_senddata(d.strm, &desc);
    t1 = now_us();
    if (rc) { lg("senddata mra=%u rc=%d", (unsigned)d.mra, rc); return -1; }
    clock_gettime(CLOCK_REALTIME, &t); t.tv_sec += 10;
    pthread_mutex_lock(&d.mu);
    while (!d.buf_back) if (pthread_cond_timedwait(&d.cv, &d.mu, &t)) break;
    ok = d.buf_back; tb = g_buf_at; pthread_mutex_unlock(&d.mu);
    t2 = now_us();
    if (ok) {
        uint32_t c = (uint32_t)(t1 - t0), ds = tb > t1 ? (uint32_t)(tb - t1) : 0, wk = t2 > tb ? (uint32_t)(t2 - tb) : 0;
        g_snd.n++; g_snd.call += c; g_snd.dsp += ds; g_snd.wake += wk;
        if (c > g_snd.call_max) g_snd.call_max = c;
        if (ds > g_snd.dsp_max) g_snd.dsp_max = ds;
        if (wk > g_snd.wake_max) g_snd.wake_max = wk;
        if (t2 - t0 > 200000u)
            lg("PACE slow packet %u: %u ms (call %u, return %u, wake %u), %u bytes; priority-10 probe's longest gap meanwhile %u ms; DSP messages meanwhile %u, the last %u ms ago; last clock snapshot %d ms ago, audio ES ring %u %%",
               (unsigned)d.mra, (unsigned)((t2 - t0) / 1000u), c / 1000u, ds / 1000u, wk / 1000u, (unsigned)pk.dlen, (unsigned)(g_probe_send / 1000u),
               g_cmd_n - cn, (unsigned)((t2 - g_cmd_at) / 1000u), g_cb.drive ? (int)((t2 - g_cb.snap_us) / 1000u) : -1, g_cb.drive ? (unsigned)g_cb.snap[CB_W_AES] : 0u);
        if (pk.dlen > DATA_MAX / 2u) { uint32_t dt = (uint32_t)(t2 - t0); if (dt > 40000u) dt = 40000u; g_pkt_us += ((int64_t)dt - (int64_t)g_pkt_us) / 8; }
    }
    if (!ok) { g_dsp_stuck = 1; lg("buffer return TIMEOUT mra=%u", (unsigned)d.mra); lg("dsp.stuck.buffer_kept: the DSP kept stream buffer %u for 10 s: only a DSP reboot frees the stream", (unsigned)d.mra); return -1; }
    if (d.mra <= 3 || d.mra % 300 == 0) lg("PKT mra=%u entries=%u data=%u", (unsigned)d.mra, (unsigned)pk.n, (unsigned)pk.dlen);
    pkt_reset();
    return 0;
}
static int ent(uint32_t a, uint32_t b)
{
    unsigned char *p = P();
    if (pk.n >= ENT_MAX && pkt_flush()) return -1;
    memcpy(p + 0x8024 + 8 * pk.n, &a, 4); memcpy(p + 0x8024 + 8 * pk.n + 4, &b, 4); pk.n++;
    return 0;
}
static int prop(unsigned type, unsigned sub, uint32_t val) { return ent(val, 0x80000000u | (type << 24) | (sub & 0xffffff)); }
static int data(const unsigned char *s, uint32_t len)
{
    while (len) {
        uint32_t room = DATA_MAX - pk.dlen, c;
        if (!room || pk.n >= ENT_MAX) { if (pkt_flush()) return -1; continue; }
        c = len < room ? len : room;
        memcpy(P() + 8 + pk.dlen, s, c);
        if (ent(pk.dlen, c)) return -1;      /* ent may flush only before writing; entry ok */
        pk.dlen += c; s += c; len -= c;
    }
    return 0;
}

/* ---------------- 1 MiB boundary of the DSP video buffer ----------------
 * The DM642 firmware keeps the video elementary stream in a 1 MiB ring (VBUF_RING).
 * A NAL unit (picture or filler) that straddles the 1 MiB wrap can fail to decode or
 * cause an AVP_EVENT_ERROR ("Stream Error Nal Size=-1" / "Nal Size=0") or a decoder spin:
 * when vddAssembleDecodeUnit_H264 (2363004: 0x81f17380, 2356132: 0x81f1bf80) sees a NAL
 * longer than the contiguous tail to the ring end, vesAssembleDataToDecode (0x81f1e990)
 * calls ves_wait_contig_or_unwrap (0x81f1e26c) to copy the tail [read, end) before the
 * ring base via QDMA (qdma_copy_words_wait 0x81f7e700). That QDMA copy writes back and
 * invalidates the cache of the destination only, so dirty tail bytes left in cache by the
 * demux's CPU memcpy are copied as stale SDRAM contents (e.g. 0xff or 0x00) and misread as
 * the NAL length.
 *
 * Fix (on-demand pre-picture PAD ending on the boundary):
 *  - Track g_vpos as the exact byte count stored in the DSP's video ES ring (avcC stored as
 *    4-byte-length SPS/PPS NALs via vbuf_avcc_bytes, plus every picture and filler NAL; cross-
 *    checked against the DSP's frm_start debug lines by vbuf_frm_start).
 *  - Before sending a picture of len bytes, if it would come within VBUF_MARGIN of (or cross)
 *    the 1 MiB boundary, pad out the exact remaining bytes before the boundary using H.264
 *    type-12 filler NALs (<= VBUF_NAL = 64 KB each, >= VBUF_FILL_MIN = 6 bytes). The next
 *    picture then starts at ring offset 0 and is read directly by the CPU without QDMA unwrap.
 *  - In both 2356132 and 2363004 DSP images, DemuxStream -> avSyncAssociateVPts (0x81f16a40)
 *    consumes pending video PTS (0x81908770 -> -1) on Picture N's first data entry; sending
 *    [prop(121,3,0), filler NALs] before [prop(121,3,0), prop(14,0,pts), picture] places the
 *    filler right before Picture N+1 with pending PTS == -1 (no SyncPoint). vdd and the H.264
 *    shim ignore type-12 filler NALs. Pictures that still straddle the boundary or contain a
 *    NAL >= 0x40000 bytes (vdd's NAL limit) are logged ("VBUF ..."). */
#define VBUF_RING   0x100000u        /* DSP video ring size */
#define VBUF_FILL_MIN 6u             /* shortest filler NAL: 4-byte length, type 12, rbsp stop bit */
#define VBUF_GUARD  0xf000u          /* kept for host tests; runtime uses VBUF_MARGIN on demand */
#define VBUF_OVER   0x1000u          /* fallback overshoot if fewer than VBUF_FILL_MIN bytes remain */
#define VBUF_MARGIN VBUF_OVER        /* minimum remaining space before wrapping a picture to offset 0 */
#define VBUF_NAL    0x10000u         /* largest filler NAL (<= 64 KB) */
static uint32_t g_vpos;              /* bytes stored in the DSP video ring this session */
static uint32_t g_vguard __attribute__((unused)) = VBUF_MARGIN, g_vguard_min __attribute__((unused)) = VBUF_MARGIN, g_vmax;
static unsigned long g_vcross;       /* pictures that straddled a boundary */
static unsigned char g_filler[VBUF_NAL];
static uint32_t video_pad_for(uint32_t len)    /* on-demand filler size before a picture of len bytes */
{
    uint32_t rem = (0u - g_vpos) & (VBUF_RING - 1);
    if (!g_vpos || !rem) return 0;                /* rem == 0: picture already starts on the boundary */
    if (len < rem && rem - len >= VBUF_MARGIN) return 0;
    /* Pad to the boundary exactly. Fewer than 6 bytes left cannot hold a filler NAL, so fall back to padding
       VBUF_OVER past it (cannot happen while every picture ends at least VBUF_MARGIN before the boundary; logged by video_pad). */
    return rem >= VBUF_FILL_MIN ? rem : rem + VBUF_OVER;
}
static int video_pad(uint32_t len)             /* pad to the 1 MiB boundary before prop(14, pts) + picture */
{
    uint32_t pad = video_pad_for(len), o;
    if (!pad) return 0;
    if (prop(121, 3, 0)) return -1;            /* select video (audio may have run since the previous picture) */
    for (o = 0; o < pad; ) {                   /* filler NALs of <= VBUF_NAL bytes; none shorter than 6 */
        uint32_t c = pad - o > VBUF_NAL ? VBUF_NAL : pad - o;
        if (pad - o - c > 0 && pad - o - c < 6) c -= 6;
        memset(g_filler, 0xff, c);
        g_filler[0] = 0; g_filler[1] = 0;      /* 4-byte NAL length (AVC format), < 64 KB */
        g_filler[2] = (unsigned char)((c - 4) >> 8); g_filler[3] = (unsigned char)(c - 4);
        g_filler[4] = 12;                      /* nal_unit_type 12 = filler data */
        g_filler[c - 1] = 0x80;                /* rbsp stop bit */
        if (data(g_filler, c)) return -1;
        o += c;
    }
    g_vpos += pad;
    if (g_vpos & (VBUF_RING - 1))
        lg("vbuf.warn.straddle: WARNING only %u bytes were left before the DSP's 1 MiB ES boundary, less than a filler NAL (%u): this filler runs %u bytes past it, and the DSP may read its length wrongly at the wrap",
           (unsigned)(pad - VBUF_OVER), VBUF_FILL_MIN, (unsigned)VBUF_OVER);
    lg("PAD %u -> %u (before %u)", (unsigned)pad, (unsigned)g_vpos, (unsigned)len);
    return 0;
}
static int video_data(const unsigned char *s, uint32_t len)
{
    uint32_t rem, o;
    rem = (0u - g_vpos) & (VBUF_RING - 1);       /* room before the next boundary when the picture starts */
    if (rem && len > rem) {
        g_vcross++;
        lg("VBUF picture of %u bytes straddles the DSP's 1 MiB ES boundary (%u bytes before it, margin %u; %lu so far): it may decode wrongly",
           (unsigned)len, (unsigned)rem, (unsigned)VBUF_MARGIN, g_vcross);
    }
    for (o = 0; o + 4 <= len; ) {                 /* 4-byte-length NALs; vdd accepts < 0x40000 bytes */
        uint32_t nl = (uint32_t)s[o] << 24 | (uint32_t)s[o + 1] << 16 | (uint32_t)s[o + 2] << 8 | s[o + 3];
        if (nl >= 0x40000u) lg("VBUF NAL of %u bytes (type %u) in a %u-byte picture: vdd takes NALs < 0x40000 bytes",
                               (unsigned)nl, o + 4 < len ? (unsigned)(s[o + 4] & 0x1f) : 0u, (unsigned)len);
        if (nl > len - o - 4) break;
        o += 4 + nl;
    }
    if (data(s, len)) return -1;
    g_vpos += len;
    if (len > g_vmax) g_vmax = len;
    return 0;
}

/* Byte count the DSP stores in its video ES ring for an avcC: ParseAVCCData (DSP 2363004 0x81f152f4, DSP 2356132
 * 0x81f1a4d4) writes each SPS and PPS back-to-back with a 4-byte length prefix; the avcC header itself and the
 * preceding 92-byte blob are not stored (e.g. a 35-byte avcC with 19-byte SPS + 5-byte PPS stores 32 bytes).
 * Multi-SPS/PPS sums are logged and checked against frm_start; an unparseable avcC falls back to its raw length. */
static uint32_t vbuf_avcc_bytes(const uint8_t *a, uint32_t n)
{
    uint32_t o, sum = 0, k, i, len; unsigned nsps, npps;
    if (n < 7) goto bad;
    nsps = a[5] & 0x1fu; o = 6;
    for (i = 0; i < nsps; i++) {
        if (o + 2 > n) goto bad;
        len = (uint32_t)a[o] << 8 | a[o + 1]; o += 2;
        if (o + len > n) goto bad;
        sum += 4u + len; o += len;
    }
    if (o + 1 > n) goto bad;
    npps = a[o++];
    for (k = 0; k < npps; k++) {
        if (o + 2 > n) goto bad;
        len = (uint32_t)a[o] << 8 | a[o + 1]; o += 2;
        if (o + len > n) goto bad;
        sum += 4u + len; o += len;
    }
    if (nsps != 1 || npps != 1)
        lg("VBUF avcC with %u SPS and %u PPS: counted as %u bytes in the DSP's ES ring (the sum of 4 + each length; checked on the DSP for 1 SPS + 1 PPS only, the frm_start lines check it here)",
           nsps, npps, (unsigned)sum);
    return sum;
bad:
    lg("vbuf.warn.avcc: WARNING the avcC (%u bytes) does not parse as SPS/PPS lists: counted as %u bytes; the DSP's ES ring count may be off (frm_start lines check it)", (unsigned)n, (unsigned)n);
    return n;
}

/* video stream header, matching BMW writer_dm642 format */
static int send_header(const uint8_t *avcc, uint32_t n, unsigned w, unsigned h)
{
    /* 92-byte video format descriptor (words LE); stock host pointers at 0x00/0x58 preserved */
    static const uint32_t tpl[23] = {
        0x0805f258, 0, 0x00010000, 0, 0, 0, 0, 0x01e00320, 0x00480000, 0x00480000, 0, 1,
        0, 0, 0, 0, 0, 0, 0, 0x00180000, 0x0000ffff, 0x20, 0x0805e1a8 };
    unsigned char blob[92];
    /* Stock vddSetupDecoder rejects container heights > 576 (and widths > 1280); c64avc reads the real size from SPS. */
    unsigned bw = w > 1280u ? 1280u : w;
    unsigned bh = h > 576u ? 480u : h;
    memcpy(blob, tpl, sizeof blob);
    blob[0x1c] = (unsigned char)bw; blob[0x1d] = (unsigned char)(bw >> 8);
    blob[0x1e] = (unsigned char)bh; blob[0x1f] = (unsigned char)(bh >> 8);
    memcpy(blob + 0x54, &n, 4);
    if (prop(121, 3, 0) || prop(121, 0x20, 0x80000002u) || prop(121, 0x21, 0x41564331u) ||
        prop(121, 0x24, 0x1f) || prop(30, 0, 2) || data(blob, sizeof blob) ||
        prop(121, 3, 0) || data(avcc, n)) return -1;
    if (d.mra == 0) g_vpos = 0;      /* first packet of this DSP session: empty ring */
    g_vpos += vbuf_avcc_bytes(avcc, n);   /* exact byte count stored in the DSP ES ring */
    if (bw != w || bh != h)
        lg("HEADER avcC=%u %ux%u (descriptor %ux%u)", (unsigned)n, w, h, bw, bh);
    else
        lg("HEADER avcC=%u %ux%u", (unsigned)n, w, h);
    return 0;
}

#include "live.inc"

/* Retired option keys accepted for backwards compatibility (logged as opt.retired and ignored).
 * Their behaviours are either always on (afmt=none, clkdbg=1, clkblk=1, nofresh=1) or belonged to
 * unused DM642 audio support (alead, ahold, duck). */
static const struct { const char *key, *why; } k_retired[] = {
    { "afmt=", "no audio track is the only mode" },
    { "clkdbg=", "debug level 100 until the DSP clock runs is always on" },
    { "clkblk=", "the DSP clock block is always used when libcicplay offers it" },
    { "nofresh=", "there is no fresh start or backlog resync" },
    { "alead=", "DM642 audio is not used" },
    { "ahold=", "DM642 audio is not used" },
    { "duck=", "DM642 audio is not used" },
};
enum { OPT_TAKEN, OPT_REFUSED, OPT_RETIRED };
/* One "key=value" option of argv[3..]; apply 0: only what it is (*why: the reason of a retired one) */
static int opt_take(const char *a, int apply, const char **why)
{
    unsigned v, i;
    for (i = 0; i < sizeof k_retired / sizeof k_retired[0]; i++)
        if (!strncmp(a, k_retired[i].key, strlen(k_retired[i].key))) { *why = k_retired[i].why; return OPT_RETIRED; }
    if (sscanf(a, "vlead=%u", &v) == 1 && v <= 2000) { if (apply) { g_vlead_arg = v; g_vlead_set = 1; } }   /* 0 allowed */
    else if (sscanf(a, "vlate=%u", &v) == 1 && v >= 1 && v <= 1000) { if (apply) g_vlate_arg = v; }
    /* dbglvl=N (1..99): DSP debug level after the initial clock-discovery phase (level 100). Level 80 emits
       "Vid Early"/"Vid Late" (ref, a, v, frm of displayed frames outside the sync window) without level 100's
       high-volume audio/property floods. While the clock block drives the clock, lower levels work; if the clock
       block stops driving, cb_want_level raises the level to at least 80 so ref lines keep the clock synced. */
    else if (sscanf(a, "dbglvl=%u", &v) == 1 && v >= 1 && v < 100) { if (apply) g_dbglvl = v; }
    /* 0 = off (same as omitting the option) */
    else if (sscanf(a, "rtprio=%u", &v) == 1 && (!v || (v >= 11 && v <= 20))) { if (apply) g_rtprio = (int)v; }
    else if (sscanf(a, "vpics=%u", &v) == 1 && (!v || (v >= 2 && v <= 32))) { if (apply) g_vpics_arg = v; }
    else if (sscanf(a, "vflow=%u", &v) == 1 && (!v || (v >= 300 && v <= 950))) { if (apply) g_vflow_arg = v; }
    else if (!strcmp(a, "dbgburst=0")) { if (apply) g_burst_p = g_burst_d = 0; }
    else if (sscanf(a, "dbgburst=%u/%u", &v, &i) == 2 && v >= 10 && v <= 3600 && i >= 1 && i <= 30 && i < v) { if (apply) { g_burst_p = v; g_burst_d = i; } }
    else return OPT_REFUSED;   /* unknown or out of range, logged */
    return OPT_TAKEN;
}

int main(int argc, char **argv)
{
    const char *logp = argc > 2 && argv[2][0] ? argv[2] : 0; int rc;
    /* argv[3..]: "key=value" options in any order: vlead=N (0..2000), dbglvl=N, vlate=N,
       rtprio=N, vflow=N, vpics=N, dbgburst=P/D. Retired (k_retired) and unknown options are logged below. */
    { int i; const char *why; for (i = 3; i < argc; i++) (void)opt_take(argv[i], 1, &why); }
    clock_gettime(CLOCK_MONOTONIC, &g_t0);
    g_log = logp ? fopen(logp, "a") : 0;
    signal(SIGPIPE, SIG_IGN);
    if (g_log) g_logfd = fileno(g_log);
    { struct sigaction sa; memset(&sa, 0, sizeof sa); sa.sa_sigaction = on_fault; sa.sa_flags = SA_SIGINFO;
      sigaction(SIGSEGV, &sa, 0); sigaction(SIGBUS, &sa, 0); }
    { pthread_t lt, lw; int lwrc = -1;
      if (g_log) lwrc = start_thread_prio(&lw, lg_thread, 10);   /* log writer thread, below the main loop */
      g_lq.run = !lwrc;
      pthread_create(&lt, 0, logger, 0);
      if (g_log && lwrc) lg("log writer thread not started (rc %d): every line waits for the HDD", lwrc); }
    if (g_log) { pthread_t pt; if (start_thread_prio(&pt, probe_thread, 10)) lg("PACE probe thread not started"); }
    if (g_rtprio) {      /* after starting the logger thread (which keeps the inherited priority) */
        struct sched_param sp; int pol = 0, was = -1, prc;
        if (!pthread_getschedparam(pthread_self(), &pol, &sp)) was = sp.sched_priority;
        memset(&sp, 0, sizeof sp); sp.sched_priority = g_rtprio;
        prc = pthread_setschedparam(pthread_self(), SCHED_RR, &sp);
        if (prc) lg("pace.rtprio: main loop priority %d -> %d refused (rc %d): it stays, libdspipc's channel threads ask for %d", was, g_rtprio, prc, g_rtprio);
        else lg("PACE main loop priority %d -> %d, libdspipc channel threads %d (rtprio)", was, g_rtprio, g_rtprio);
    }
    lg("cicaalive start pid=%d", getpid());
    thr_mark(TH_MAIN); cpu_report(now_us());   /* baseline for the first PACE cpu line */
    { int i; for (i = 3; i < argc; i++) { const char *why = ""; int k = opt_take(argv[i], 0, &why);
        if (k == OPT_RETIRED) lg("opt.retired: OPTION RETIRED: \"%s\" is no longer an option (%s): ignored, nothing changes", argv[i], why);
        else if (k == OPT_REFUSED) lg("OPTION REFUSED: \"%s\" (unknown or out of range), its default is used", argv[i]); } }
    rc = live(0);
    if (rc && g_dsp_stuck) { lg("the DSP is stuck: exit %d, the plugin reboots the DSP before the next session", AAP_EXIT_DSP_STUCK); rc = AAP_EXIT_DSP_STUCK; }
    g_quit = 1; usleep(120000); mq_drain();
    lg("cicaalive exit rc=%d", rc);
    g_lq_quit = 1; pthread_mutex_lock(&g_lq.mu); g_lq.run = 0; pthread_mutex_unlock(&g_lq.mu); lg_drain();
    if (g_log) fclose(g_log);
    return rc;
}
