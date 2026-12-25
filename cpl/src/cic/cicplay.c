/* libcicplay.so - wired CarPlay for the BMW CIC HIGH (QNX 6.3.2 / SH4).
 *
 * Loaded on demand (dlopen) by CPPlugin from CPL_DIR, like libcicaa is by
 * AAPlugin. Wired only: the iPhone on the CIC's USB port carries both iAP2
 * (com.apple.carkit.service through usbmux/lockdown) and AirPlay (TCP over the
 * phone's CDC-NCM interface, IPv6 link-local). No Bluetooth, no Wi-Fi.
 *
 * cicplay_start() spawns one worker:
 *   MFi identity -> AirPlay receiver -> iPhone on USB (CarPlay mode, lockdown,
 *   carkit, NCM) -> iAP2 wired link -> phone opens AirPlay -> screen + audio.
 *
 * The platform backends are the CIC's (this directory): usb_iphone_qnx.c,
 * video_dsp.c, audio_dsp.c, cic_entropy.c.
 *
 * The media backends (video_dsp.c: the /cpl_live ring that cicaalive reads
 * and feeds to the DM642; audio_dsp.c + audio_dra300.c: the DRA300's decoder 3,
 * CarPlay's only sound path) are opened only while CPPlugin holds the CIC's
 * video route (cicplay_video_route(1), after its busy checks passed) and
 * closed when it gives the route back. Until then the phone's picture and
 * sound are dropped here, so nothing of CarPlay touches the ring while
 * Android Auto may be using it. The codec configuration and the open
 * audio streams are remembered and handed over when the route comes.
 *
 * Voice (voice_qnx.c): Siri, calls and alerts (stream 100 except
 * "media"/"compatibility") and prompts (every stream 101) are LPCM, or Opus over Wi-Fi,
 * and go to io-audio instead of the DSP: FABSDS, and FABNavi for the prompts. The phone's microphone gets FACBMIC.
 * Neither touches the rings, so voice streams are taken whether or not the route is
 * ours. CPPlugin polls cicplay_voice_wanted() and requests audio connection
 * 0x31 while it is 1 (FABSDS is audible and FACBMIC live only under 0x31),
 * telling us with cicplay_voice_connection(); the same for the prompts with
 * cicplay_prompt_wanted() / cicplay_prompt_connection() and connection 0x58 (BMW's
 * navigation voice, which the car mixes over the music). FACBMIC, FABSDS and FABNavi
 * are held open while the route is ours, so BMW's speech service does not take them.
 *
 * Inputs from the plugin (cicplay_input) are queued and sent by a thread of
 * this library: the plugin calls it on the HMI thread, which must never wait
 * on the phone's network. The Siri button is CICPLAY_IN_BUTTON with
 * AIRPLAY_BUTTON_SIRI (airplay_button sends requestSiri down/up).
 *
 * Logging: only when CPL_LOGS_ON exists; then libcarplay's lines go to
 * CPL_LOGDIR/cicplay.log through cp_log_sink (never HmiMain's stderr). */
#include <fcntl.h>
#include <pthread.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <sys/uio.h>
#include <time.h>
#include <unistd.h>

#ifdef __QNXNTO__
#include <sys/neutrino.h>              /* ClockId: the idle thread's CPU time */
#endif

#include "airplay/airplay.h"
#include "airplay/ap_mirror.h"
#include "cp_log.h"
#include "cp_mfi.h"
#include "cpl_messages.h"
#include "cpl_paths.h"
#include "../plugin/dark_mode.h"
#include "dsp_hooks.h"
#include "file_writer.h"
#include "gps_time.h"
#include "input_latency.h"
#include "cpl_name.h"
#include "cpl_oem_icon.h"
#include "iap2/iap2.h"
#include "cpl_meta_iap2.h"
#include "nav_align.h"
#include "ndr_gps.h"
#include "net/cp_net.h"
#include "audio.h"
#include "audio_dra300.h"
#include "usb_iphone.h"
#include "video.h"
#include "rgb_mailbox.h"
#include "usb_qnx.h"
#include "usb_rtl8821cu_qnx.h"
#include "voice_qnx.h"
#include "net/cp_mdns.h"
#include "wireless/cp_wireless.h"
#include "wireless/ap_mlme.h"

#define TAG "cicplay"

static pthread_mutex_t g_lock = PTHREAD_MUTEX_INITIALIZER;
static char g_status[128] = "not started";
static char g_result[192] = "";
static volatile int g_busy = 0;
static volatile int g_stop = 0;
static volatile int g_closed = 0;          /* the wired iAP2 link ended */
static volatile int g_video_ready = 0;     /* codec configuration seen this session */
static volatile int g_location_wanted = 0;
static volatile int g_request_ui = 0;      /* phone -> car requestUI (OEM exit icon tapped) */
static volatile int g_call_mode = 0;       /* modesChanged appStateID==2 (phoneCall) */
static volatile int g_telephony_open = 0;  /* stream 100 audio_type=="telephony" open */
static volatile int g_alert_open = 0;      /* stream 100 audio_type=="alert" open */
static unsigned g_loc_logged_flags = ~0u;  /* last logged extended-GPS flags and time source (under g_lock) */
/* The time of the car's positions (gps_time.h), kept for the process's life: one GPS time does for the boot. Under
 * g_lock, as the three below. */
static struct gps_clock g_gps_clock;
static int g_loc_untimed;                  /* a position was not sent for want of a time (logged once a session) */
static int g_gps_rolled_logged;
static long long g_loc_wanted_ms;          /* since when the phone wants positions */
static volatile enum airplay_state g_state = AIRPLAY_STATE_LISTENING;
/* When 0x4301 went out (CLOCK_MONOTONIC ms, 0 = not yet or the phone came):
 * the phone must connect to AirPlay within AIRPLAY_CONNECT_MS so the page does
 * not stay on "connecting" indefinitely. */
#define AIRPLAY_CONNECT_MS 30000
static volatile long long g_start_sent_ms;
static volatile int g_dongle_lost; /* the last session ended because its Wi-Fi dongle was unplugged */
static volatile int g_last_end;    /* cicplay_last_end(): CICPLAY_END_* of the last session, | CICPLAY_END_WIRELESS */
/* Set once the phone has connected to AirPlay in this session. If it drops
 * back to LISTENING (e.g. an aborted pair-setup), the AIRPLAY_CONNECT_MS
 * timeout restarts so the page does not hang on "Waiting for the iPhone". */
static volatile int g_phone_came;

/* The priority of the worker and, by inheritance, of libcicplay's receive threads: the HMI thread's, round robin. */
#define CPL_SESSION_PRIO 11

static long long mono_ms(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (long long)t.tv_sec * 1000 + t.tv_nsec / 1000000;
}
/* Set while the session runs; the input thread takes g_lock so it never races
 * airplay_stop / iap2_client_stop. */
static struct airplay_server *g_airplay = NULL;
static struct iap2_client *g_iap2 = NULL;
static int g_wireless_mode = 0;
static struct cp_wireless *g_wireless = NULL;
static struct cp_stream *g_pending_bt_stream = NULL;
static char g_bt_peer[24] = "";
static volatile int g_bt_drop_req = 0;
/* Which of several phones is here (under g_lock). The Wi-Fi shows a phone under an address of its own, so the first one
 * to join after the Bluetooth link came is taken for the phone on that link, and remembered (bt_stack.h). */
static uint8_t g_sta[6];
static int g_sta_here, g_sta_fresh; /* fresh: joined as the first after the Bluetooth link */
static int g_bt_waits_sta;
/* What the phone itself said in AirPlay's SETUP (under g_lock): certain, unlike the guess above. */
static char g_said_bt[18];
static uint8_t g_said_wifi[6];
static int g_said_has_wifi;
/* Calling the phone back over Bluetooth once it has left CarPlay (bt_stack_recall): an iPhone whose Wi-Fi dropped
 * comes back to our Wi-Fi by itself but starts CarPlay only after the accessory's Bluetooth reconnect (Apple's
 * CarPlay spec, 23.2.5 and 23.2.5.6). Set by the plugin (CICPLAY_IN_RECALL) and cp_ctrl, done by the worker. */
static volatile int g_recall_off;         /* CPL_RECALL_HOLD until CPL_RECALL_ALLOW */
static volatile int g_recall_now;         /* CPL_RECALL_NOW waits for the worker */
static volatile int g_recall_unpublished; /* the phone is on our Wi-Fi without _carplay-ctrl._tcp */

/* ---------------- media: only while the plugin holds the route ---------------- */
#define AUDIO_SLOTS 4                  /* stream types 100..103 */
struct audio_slot {
    int open;                      /* the phone has this stream open */
    int voice;                     /* goes to voice_qnx (FABSDS), never the DSP */
    struct voice_stream *vs;       /* NULL if the voice output did not take it */
    enum audio_codec codec;
    int rate, channels;
    char label[32];
};

struct session {
    struct video *video;           /* non-NULL only while the route is ours */
    struct audio *audio;
    struct audio_stream *audio_streams[AUDIO_SLOTS];
    struct audio_slot slots[AUDIO_SLOTS];
    uint8_t video_cfg[1024];       /* last avcC of the main screen */
    size_t video_cfg_len;
    uint8_t mirror_cfg[1024];      /* last avcC of the screen mirroring stream */
    size_t mirror_cfg_len;
    /* The screen mirroring sound (AAC-ELD): open while the phone has it set up; its output only while the route is
     * ours, as the CarPlay media slots (under g_audio_lock). */
    int mirror_audio_open, mirror_audio_rate, mirror_audio_channels;
    struct audio_stream *mirror_audio;
};

/* Screen mirroring (every wireless session, beside CarPlay): the receiver, and whether a mirroring stream is up (it then owns the
 * picture: CarPlay's frames are dropped) and has given its avcC. */
static struct ap_mirror *g_mirror = NULL;
static volatile int g_mirror_live = 0;
static volatile int g_mirror_ready = 0;
/* A mirroring sender cannot be asked for an IDR. So the frames since its last IDR are kept (under g_video_lock), and
 * when the DSP side needs a key frame (the route just opened, frames dropped) they are given again instead; not when
 * it is only behind (key_frame_serve). Capped below the 2 MB ring: past the cap nothing is kept until the next IDR. */
#define MIRROR_GOP_MAX_BYTES (1536u * 1024u)
#define MIRROR_GOP_MAX_FRAMES 150
static uint8_t *g_gop;
static size_t g_gop_len, g_gop_cap;
static uint32_t g_gop_lens[MIRROR_GOP_MAX_FRAMES];
static int g_gop_n;
static int g_gop_over;      /* past the cap since the last IDR */

/* Separate mutexes for video (s->video, s->video_cfg*) and audio (s->audio,
 * s->slots, s->audio_streams) against the AirPlay threads (callbacks) and the
 * worker (route changes). Keeping them disjoint ensures the screen thread
 * (which can drop to sporadic prio 8 on large frames) never blocks audio
 * packets, and media_apply/media_close never nest locks. */
static pthread_mutex_t g_video_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_mutex_t g_audio_lock = PTHREAD_MUTEX_INITIALIZER;
static volatile int g_route_req = 0;       /* plugin: 1 = the CIC's video route is ours */
static int g_route_on = 0;                 /* worker: what was last applied */
/* Plugin (HMI thread): 1 while CarPlay's picture is (or is wanted) on screen, 0 while hidden
 * (background audio, another source, CIC pages over CarPlay). Default 1 so an older plugin or
 * standalone build keeps streaming as before. */
static volatile int g_screen_visible = 1;
static volatile int g_video_need_idr = 0;  /* drop non-IDR CarPlay frames after hiding until an IDR */
#define HIDDEN_TAKE_DELAY_MS 1000
#define MIRROR_SETTLE_MS 2500
static int g_hidden_take_delay_ms = HIDDEN_TAKE_DELAY_MS;
static int g_hidden_vis_was = 1;
static long long g_hidden_since_ms = 0;
static int g_hidden_took = 0;
static volatile int g_mirror_session = 0;  /* 1 between on_mirror_session(1) and on_mirror_session(0) */
static long long g_mirror_end_ms = 0;      /* mono_ms() when mirroring ended while hidden (under g_lock) */
void cicplay_l1_release(const char *why);  /* rgb_route.c: L1 handed back, the camera bound back (idempotent) */
static volatile int g_want_key_frame = 0;  /* an IDR is needed: the decoder has no references (KEY_FRAME_NEED) */
static volatile int g_want_catch_up = 0;   /* an IDR would let the DSP drop what it is behind on (KEY_FRAME_CATCH_UP) */
static unsigned long g_mirror_cu_skipped;  /* worker: catch-up asks not served in this mirroring stream */
/* Wakes the worker immediately for a key frame request instead of waiting for
 * its 200 ms poll tick. */
static pthread_mutex_t g_wake_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t g_wake_cond;
static int g_wake = 0;
static pthread_once_t g_wake_once = PTHREAD_ONCE_INIT;
static volatile int g_voice_conn = 0;      /* plugin: connection 0x31 granted (for the log) */
static volatile int g_prompt_conn = 0;     /* plugin: connection 0x58 granted (for the log) */
/* This Connect offered the native 1280x480 route (rgb_route.c, L1): set by the worker before
 * the phone is reached, read by CPPlugin at display start (cicplay_rgb_offered). */
static volatile int g_rgb_offered = 0;

/* The name the phone shows, read again at each Connect (the stick may have changed it). */
static const char *car_name(void)
{
    static char name[CPL_NAME_MAX];
    cpl_name_read(CPL_NAME_TXT, CPL_NAME, name, sizeof(name));
    return name;
}

/* ---------------- logging ---------------- */
/* Called with cp_log's lock held: the line only goes into the buffer of the log's writer thread
 * (file_writer.h), never to the disk from here, so periodic slow flash/HDD writes (tens to
 * hundreds of ms) cannot stall lwIP, audio, or other threads waiting on the log lock.
 * Lines that do not fit are counted, and the count is logged once there is room. */
#define LOG_BUF (256u << 10)
#define LOG_PRIO 10                    /* below the receive threads (11) */
static struct cp_fw *g_log;
static unsigned long g_log_lost;
static volatile int g_log_check;       /* at each Connect: is cicplay.log still the file we write to? */
static void sink_file(const char *line)
{
    struct iovec iov[2];
    if (g_log_check) {
        g_log_check = 0;
        if (g_log && !cp_fw_is_file(g_log, CPL_LOGDIR "/cicplay.log")) {
            cp_fw_close(g_log);          /* reopen if the log file was moved or removed between sessions */
            g_log = NULL;
        }
    }
    if (!g_log) {
        int fd = open(CPL_LOGDIR "/cicplay.log", O_WRONLY | O_CREAT | O_APPEND, 0644);
        if (fd < 0)
            return;
        g_log = cp_fw_open(fd, LOG_BUF, LOG_PRIO);   /* stays open until the file is replaced */
        if (!g_log) {
            close(fd);
            return;
        }
    }
    if (g_log_lost) {
        char t[80];
        iov[0].iov_base = t;
        iov[0].iov_len = (size_t)snprintf(t, sizeof(t), "(%lu log lines lost: the disk was too slow)\n", g_log_lost);
        if (cp_fw_put(g_log, iov, 1) == 0)
            g_log_lost = 0;
    }
    iov[0].iov_base = (void *)line;
    iov[0].iov_len = strlen(line);
    iov[1].iov_base = "\n";
    iov[1].iov_len = 1;
    if (cp_fw_put(g_log, iov, 2))
        g_log_lost++;
}
static void sink_drop(const char *line) { (void)line; }

/* Never stderr: libcarplay runs inside HmiMain. */
static void log_setup(void)
{
    if (access(CPL_LOGS_ON, F_OK) == 0) {
        mkdir(CPL_LOGDIR, 0755);
        g_log_check = 1;
        cp_log_sink = sink_file;
        cp_log_threshold = CP_LOG_DEBUG;
    } else {
        /* Logs off: no line is formatted (cp_log returns at once) and the hot paths skip the
         * statistics that only feed log lines (CP_LOG_ON). The plugin's status and page do
         * not go through cp_log. The sink stays as a guard: never stderr. */
        cp_log_sink = sink_drop;
        cp_log_threshold = CP_LOG_OFF;
    }
}

static void status(const char *s)
{
    pthread_mutex_lock(&g_lock);
    snprintf(g_status, sizeof(g_status), "%s", s);
    pthread_mutex_unlock(&g_lock);
    LOGI(TAG, "STATUS %s", s);
}

/* Which codecs /info offers besides LPCM. Over USB none, so wired audio stays uncompressed LPCM and avoids
 * software decoding on the SH4 (offering buffered stream 103 causes iOS apps such as Safari to select AAC).
 * Over Wi-Fi the phone sends no LPCM (with only LPCM offered it sets up no audio at all), so media is offered
 * as AAC-LC on stream 102, decoded by the DRA300 (audio_dsp.c). Buffered
 * stream 103 is left disabled (untested on hardware; stream 102 is sufficient). Siri, calls, prompts and the
 * microphone are offered as Opus over Wi-Fi (voice_qnx.c). */
static void offer_codecs(struct airplay_config *ac, int wireless)
{
    ac->main_high_aac = wireless != 0;
    ac->voice_opus = wireless != 0;
    ac->main_buffered = false;
    ac->buffered_lead_ms = CPL_HOLD_OUT_MS;   /* not the target: the hold keeps its lead (cpl_paths.h) */
    LOGI(TAG, "audio offered as %s", wireless ? "LPCM, AAC-LC (media, stream 102) and Opus (voice)"
                                              : "LPCM only (cable)");
}

/* ---------------- media backends (caller holds g_audio_lock / g_video_lock) ---------------- */
static void media_open_stream(struct session *s, int i)
{
    struct audio_slot *a = &s->slots[i];
    audio_stream_close(s->audio_streams[i]);
    s->audio_streams[i] = a->open && !a->voice && s->audio
                              ? audio_stream_open(s->audio, a->label, a->codec, a->rate, a->channels)
                              : NULL;
}

#define MIRROR_AUDIO_LABEL "mirroring sound"

static void media_open_mirror_audio(struct session *s)
{
    audio_stream_close(s->mirror_audio);
    s->mirror_audio = s->mirror_audio_open && s->audio
                          ? audio_stream_open(s->audio, MIRROR_AUDIO_LABEL, AUDIO_AAC_ELD, s->mirror_audio_rate,
                                              s->mirror_audio_channels)
                          : NULL;
}

static void media_close(struct session *s)
{
    pthread_mutex_lock(&g_audio_lock);
    for (int i = 0; i < AUDIO_SLOTS; i++) {
        audio_stream_close(s->audio_streams[i]);
        s->audio_streams[i] = NULL;
    }
    audio_stream_close(s->mirror_audio);
    s->mirror_audio = NULL;
    audio_stop(s->audio);
    s->audio = NULL;
    pthread_mutex_unlock(&g_audio_lock);

    pthread_mutex_lock(&g_video_lock);
    video_close(s->video);
    s->video = NULL;
    pthread_mutex_unlock(&g_video_lock);
}

/* Worker thread: applies the plugin's route request. */
static void media_apply(struct session *s)
{
    int want = g_route_req;
    if (want == g_route_on)
        return;
    g_route_on = want;
    /* FACBMIC is opened at the first picture and kept open until the session
     * ends (voice_stop), route or not: a call or Siri with the picture hidden
     * still needs it, and BMW's speech service must not get it first. */
    if (want)
        voice_capture_want(1);
    if (want) {
        LOGI(TAG, "video route ours: DSP output on");
        pthread_mutex_lock(&g_video_lock);
        s->video = video_open(NULL, NULL);
        if (!s->video)
            LOGE(TAG, "video backend did not open");
        else if (g_mirror_live && s->mirror_cfg_len)
            video_configure(s->video, VIDEO_H264, s->mirror_cfg, s->mirror_cfg_len);
        else if (!g_mirror_live && s->video_cfg_len)
            video_configure(s->video, VIDEO_H264, s->video_cfg, s->video_cfg_len);
        pthread_mutex_unlock(&g_video_lock);

        pthread_mutex_lock(&g_audio_lock);
        {
            struct dra_out_cfg c;
            dra_out_cfg_default(&c);
            LOGI(TAG, "audio: DRA300 decoder 3 (pull mode, %d packs a buffer, target %d ms; prompts on FABNavi under 0x58)",
                 c.pull_packs, c.target_ms);
            s->audio = audio_start(&c);
        }
        if (!s->audio)
            LOGE(TAG, "[cicplay.audio.no_output] the DRA300 writer did not start: no CarPlay sound in this display "
                      "(no other path)");
        for (int i = 0; i < AUDIO_SLOTS; i++)
            media_open_stream(s, i);
        media_open_mirror_audio(s);
        pthread_mutex_unlock(&g_audio_lock);
        g_want_key_frame = 1;      /* frames were dropped until now */
    } else {
        LOGI(TAG, "video route given back: DSP output off");
        media_close(s);
    }
    /* Release L1 and rebind capture immediately once the video route ends rather than waiting for the
     * plugin's next HMI executor tick (which can be delayed under heavy CPU load). Idempotent. */
    if (!want)
        cicplay_l1_release("video route given back");
}

/* video_dsp.c's thread: the DSP writer wants an IDR. Returns at once; the
 * worker sends it. */
static void wake_init(void)
{
    pthread_condattr_t ca;
    pthread_condattr_init(&ca);
    pthread_condattr_setclock(&ca, CLOCK_MONOTONIC);
    pthread_cond_init(&g_wake_cond, &ca);
    pthread_condattr_destroy(&ca);
}

static void wake_worker(void)
{
    pthread_once(&g_wake_once, wake_init);
    pthread_mutex_lock(&g_wake_lock);
    g_wake = 1;
    pthread_cond_signal(&g_wake_cond);
    pthread_mutex_unlock(&g_wake_lock);
}

/* The worker's tick: up to ms, less if wake_worker() is called. */
static void worker_wait(long ms)
{
    struct timespec ts;
    pthread_once(&g_wake_once, wake_init);
    clock_gettime(CLOCK_MONOTONIC, &ts);
    ts.tv_sec += ms / 1000;
    ts.tv_nsec += (ms % 1000) * 1000000L;
    if (ts.tv_nsec >= 1000000000L) {
        ts.tv_sec++;
        ts.tv_nsec -= 1000000000L;
    }
    pthread_mutex_lock(&g_wake_lock);
    while (!g_wake && pthread_cond_timedwait(&g_wake_cond, &g_wake_lock, &ts) == 0)
        ;
    g_wake = 0;
    pthread_mutex_unlock(&g_wake_lock);
}

static void on_key_frame_request(void *user, enum key_frame_reason reason)
{
    (void)user;
    if (reason == KEY_FRAME_CATCH_UP)
        g_want_catch_up = 1;
    else
        g_want_key_frame = 1;
    wake_worker();
}

/* ---------------- AirPlay callbacks ---------------- */
static void on_video_config(void *user, int stream_type, enum airplay_video_codec codec,
                            const uint8_t *record, size_t len)
{
    struct session *s = user;
    if (stream_type != AIRPLAY_STREAM_MAIN_SCREEN)
        return;                     /* no instrument cluster stream is offered */
    if (codec != AIRPLAY_VIDEO_H264) {
        LOGE(TAG, "phone chose HEVC (%lu-byte record), which the DM642 cannot decode (HEVC is not offered)",
             (unsigned long)len);
        return;
    }
    if (!record || len == 0 || len > sizeof(s->video_cfg)) {
        LOGE(TAG, "H.264 configuration of %lu bytes not taken", (unsigned long)len);
        return;
    }
    pthread_mutex_lock(&g_video_lock);
    memcpy(s->video_cfg, record, len);
    s->video_cfg_len = len;
    int rc = s->video && !g_mirror_live ? video_configure(s->video, VIDEO_H264, record, len) : 0;
    pthread_mutex_unlock(&g_video_lock);
    if (rc == 0)
        g_video_ready = 1;
}

/* Main screen receive thread scheduling, applied before each frame. At flat priority 11, decrypting heavy
 * navigation video (~300 KB/s) can starve HmiMain's priority-9 executor and navigation workers (triggering
 * watchdog resets on B1107-501-1121A), while flat priority 8 stalls decryption behind busy startup tasks.
 * SCHED_SPORADIC gives priority 11 for a 20 ms budget per 100 ms period (20 % CPU cap, max_repl 32 so many
 * short TCP reads per frame do not exhaust replenishments and large keyframes finish within one budget),
 * dropping to priority 8 beyond that; falls back to round-robin at priority 8 if the kernel refuses it.
 * Frames with no active video route are not decrypted at all. */
#define CPL_SCREEN_PRIO_HI 11
#define CPL_SCREEN_PRIO 8
#define CPL_SCREEN_BUDGET_MS 20
#define CPL_SCREEN_PERIOD_MS 100
#define CPL_SCREEN_MAX_REPL 32
#define CPL_SCREEN_MAX_REPL_FALLBACK 8
struct screen_prio {
    pthread_t thread;
    int set;
};
static struct screen_prio g_screen_low;   /* CarPlay's main screen thread */
static struct screen_prio g_mirror_low;   /* the mirroring stream's thread */

/* Applies the screen threads' scheduling to the calling thread, once per thread. */
static void screen_prio(struct screen_prio *p)
{
    if (!p->set || !pthread_equal(p->thread, pthread_self())) {
        struct sched_param sp;
        int policy = SCHED_RR, was = -1, rc = -1;
        pthread_getschedparam(pthread_self(), &policy, &sp);
        was = sp.sched_priority;
#if defined(__QNXNTO__) && defined(SCHED_SPORADIC) && defined(sched_ss_low_priority)
        {
            static const int repls[2] = {CPL_SCREEN_MAX_REPL, CPL_SCREEN_MAX_REPL_FALLBACK};
            for (int i = 0; i < 2; i++) {
                memset(&sp, 0, sizeof sp);
                sp.sched_priority = CPL_SCREEN_PRIO_HI;
                sp.sched_ss_low_priority = CPL_SCREEN_PRIO;
                sp.sched_ss_max_repl = repls[i];
                sp.sched_ss_repl_period.tv_sec = 0;
                sp.sched_ss_repl_period.tv_nsec = CPL_SCREEN_PERIOD_MS * 1000000L;
                sp.sched_ss_init_budget.tv_sec = 0;
                sp.sched_ss_init_budget.tv_nsec = CPL_SCREEN_BUDGET_MS * 1000000L;
                rc = pthread_setschedparam(pthread_self(), SCHED_SPORADIC, &sp);
                if (rc == 0) {
                    LOGI(TAG, "screen thread priority %d -> sporadic: %d for %d ms in each %d ms (max_repl %d), else %d: rc 0",
                         was, CPL_SCREEN_PRIO_HI, CPL_SCREEN_BUDGET_MS, CPL_SCREEN_PERIOD_MS, repls[i], CPL_SCREEN_PRIO);
                    break;
                }
                LOGW(TAG, "screen.prio.sporadic: max_repl %d refused (rc %d)", repls[i], rc);
            }
            if (rc != 0)
                LOGW(TAG, "screen.prio.sporadic: refused (rc %d): round robin at %d instead", rc, CPL_SCREEN_PRIO);
        }
#endif
        if (rc != 0) {
            memset(&sp, 0, sizeof sp);
            sp.sched_priority = CPL_SCREEN_PRIO;
            rc = pthread_setschedparam(pthread_self(), SCHED_RR, &sp);
            LOGI(TAG, "screen thread priority %d -> %d (round robin): rc %d", was, CPL_SCREEN_PRIO, rc);
        }
        p->thread = pthread_self();
        p->set = 1;
    }
}

/* 1 if the access unit (4-byte NAL lengths) has an IDR slice. */
static int au_has_idr(const uint8_t *data, size_t len)
{
    size_t pos = 0;
    while (pos + 5 <= len) {
        uint32_t n = ((uint32_t)data[pos] << 24) | ((uint32_t)data[pos + 1] << 16) | ((uint32_t)data[pos + 2] << 8) |
                     data[pos + 3];
        if ((data[pos + 4] & 0x1f) == 5)
            return 1;
        if (n > len - pos - 4)
            break;
        pos += 4 + n;
    }
    return 0;
}

static int on_video_wanted(void *user, int stream_type)
{
    (void)user;
    if (stream_type != AIRPLAY_STREAM_MAIN_SCREEN)
        return 0;
    screen_prio(&g_screen_low);
    if (!g_route_on || !g_screen_visible || g_mirror_live) {
        g_video_need_idr = 1;
        return 0; /* undecrypted: picture hidden, route off, or mirroring owns the screen */
    }
    return 1;
}

static void on_video_frame(void *user, int stream_type, const uint8_t *data, size_t len,
                           uint64_t timestamp_ns)
{
    struct session *s = user;
    (void)timestamp_ns;
    if (stream_type != AIRPLAY_STREAM_MAIN_SCREEN)
        return;
    pthread_mutex_lock(&g_video_lock);
    if (s->video && !g_mirror_live && g_screen_visible) {
        if (g_video_need_idr) {
            if (!au_has_idr(data, len)) {
                pthread_mutex_unlock(&g_video_lock);
                return;
            }
            g_video_need_idr = 0;
        }
        video_frame_length4(s->video, data, len);
    }
    pthread_mutex_unlock(&g_video_lock);
}

/* ---------------- screen mirroring callbacks (ap_mirror.h) ---------------- */

static void gop_clear(void)
{
    g_gop_len = 0;
    g_gop_n = 0;
    g_gop_over = 0;
}

/* Caller holds g_video_lock. */
static void gop_add(const uint8_t *data, size_t len)
{
    if (au_has_idr(data, len))
        gop_clear();
    else if (g_gop_n == 0 || g_gop_over)
        return;                   /* no IDR kept: nothing to add to */
    if (g_gop_n >= MIRROR_GOP_MAX_FRAMES || g_gop_len + len > MIRROR_GOP_MAX_BYTES) {
        LOGI(TAG, "mirroring: %d frames (%lu KB) since the last IDR: no more kept until the next one", g_gop_n,
             (unsigned long)(g_gop_len / 1024));
        g_gop_n = 0;
        g_gop_len = 0;
        g_gop_over = 1;
        return;
    }
    if (g_gop_len + len > g_gop_cap) {
        size_t cap = g_gop_cap ? g_gop_cap : 256u * 1024u;
        while (cap < g_gop_len + len)
            cap *= 2;
        if (cap > MIRROR_GOP_MAX_BYTES)
            cap = MIRROR_GOP_MAX_BYTES;
        uint8_t *grown = realloc(g_gop, cap);
        if (!grown) {
            LOGW(TAG, "[cicplay.mirror.gop_nomem] no memory for %lu KB of kept frames: none kept until the next IDR",
                 (unsigned long)(cap / 1024));
            gop_clear();
            g_gop_over = 1;
            return;
        }
        g_gop = grown;
        g_gop_cap = cap;
    }
    memcpy(g_gop + g_gop_len, data, len);
    g_gop_len += len;
    g_gop_lens[g_gop_n++] = (uint32_t)len;
}

/* Worker: the DSP side wants a key frame while mirroring. */
static void mirror_replay(struct session *s)
{
    int n = 0;
    size_t off = 0;
    pthread_mutex_lock(&g_video_lock);
    if (s->video && g_mirror_live) {
        for (n = 0; n < g_gop_n; n++) {
            video_frame_length4(s->video, g_gop + off, g_gop_lens[n]);
            off += g_gop_lens[n];
        }
    }
    pthread_mutex_unlock(&g_video_lock);
    LOGI(TAG, "mirroring: key frame wanted: %s", n ? "the frames since the last IDR given again"
                                                   : "none kept (waiting for the phone's next IDR)");
    if (n)
        LOGD(TAG, "mirroring: %d frames, %lu KB given again", n, (unsigned long)(off / 1024));
}

/* Worker: serves a key frame ask once the route is ours, at most every 500 ms (since: ms since the last one served).
 * CarPlay: either reason sends the phone forceKeyFrame. Screen mirroring: no IDR can be asked of the sender. An ask
 * for lost references gives the kept frames since its last IDR again (mirror_replay); a catch-up ask (the DSP is
 * only behind) is not served, as those frames would only add to the backlog it is behind on (each replay brought
 * more catch-up asks: arrival-to-flip grew to 5 s). 1 if something was served. */
static int key_frame_serve(struct session *s, struct airplay_server *airplay, long since)
{
    if (!g_mirror_live)
        g_mirror_cu_skipped = 0;
    if (!g_route_on)
        return 0;
    if (g_mirror_live) {
        if (g_want_catch_up) {
            g_want_catch_up = 0;
            if (++g_mirror_cu_skipped == 1)
                LOGI(TAG, "mirroring: the DSP is behind: nothing given again (it catches up by itself)");
            else
                LOGD(TAG, "mirroring: the DSP is behind: nothing given again (%lu catch-up asks)",
                     g_mirror_cu_skipped);
        }
        if (!g_want_key_frame || since < 500)
            return 0;
        g_want_key_frame = 0;
        mirror_replay(s);
        return 1;
    }
    if (!g_screen_visible) {
        g_want_catch_up = 0;
        return 0;
    }
    if (airplay_screen_back_running(airplay))
        return 0;
    if (!(g_want_key_frame || g_want_catch_up) || since < 500)
        return 0;
    g_want_key_frame = 0;
    g_want_catch_up = 0;
    {
        int rc = airplay_force_key_frame(airplay);
        LOGD(TAG, "key frame requested: %d", rc);
    }
    return 1;
}

/* Worker: pauses the phone's screen stream (changeModes Main Screen Take -> phone sends TEARDOWN 110) once the
 * CarPlay picture has been hidden for g_hidden_take_delay_ms, and gives Main Screen back at once on return
 * (airplay_screen_return + forceKeyFrame). Debouncing avoids tearing down stream 110 on brief switches. */
static void hidden_screen_reset(void)
{
    g_hidden_vis_was = g_screen_visible;
    g_hidden_since_ms = 0;
    g_hidden_took = 0;
    pthread_mutex_lock(&g_lock);
    g_mirror_end_ms = 0;
    pthread_mutex_unlock(&g_lock);
}

static void hidden_screen_tick(struct airplay_server *airplay, long long now_ms)
{
    if (!airplay || g_state != AIRPLAY_STATE_ACTIVE || !g_video_ready) {
        if (g_state != AIRPLAY_STATE_ACTIVE)
            hidden_screen_reset();
        return;
    }
    int vis = g_screen_visible;
    if (vis) {
        long long mirror_end = 0;
        pthread_mutex_lock(&g_lock);
        mirror_end = g_mirror_end_ms;
        g_mirror_end_ms = 0;
        pthread_mutex_unlock(&g_lock);
        if (!g_hidden_vis_was || g_hidden_took || mirror_end > 0) {
            int took = g_hidden_took;
            g_hidden_vis_was = 1;
            g_hidden_since_ms = 0;
            g_hidden_took = 0;
            if (!g_mirror_session && !g_mirror_live) {
                if (took || mirror_end > 0 || !airplay_screen_active(airplay)) {
                    int delay_ms = 0;
                    if (mirror_end > 0) {
                        long long rem = MIRROR_SETTLE_MS - (now_ms - mirror_end);
                        if (rem > 0)
                            delay_ms = (int)rem;
                    }
                    int rc = airplay_screen_return(airplay, delay_ms);
                    g_want_key_frame = 1;
                    LOGI(TAG, "picture visible again: returning Main Screen (delay %d ms, rc %d)", delay_ms, rc);
                } else {
                    g_want_key_frame = 1;
                    LOGI(TAG, "picture visible again: stream 110 still open, requesting key frame");
                }
            }
        }
        return;
    }
    if (g_hidden_vis_was) {
        g_hidden_vis_was = 0;
        g_hidden_since_ms = now_ms ? now_ms : 1;
        if (airplay_screen_back_running(airplay))
            airplay_screen_back_cancel(airplay);
    } else if (!g_hidden_since_ms) {
        g_hidden_since_ms = now_ms ? now_ms : 1;
    }
    if (!g_hidden_took && !g_mirror_session && !g_mirror_live &&
        now_ms - g_hidden_since_ms >= g_hidden_take_delay_ms) {
        if (airplay_screen_active(airplay)) {
            if (airplay_take_screen(airplay, true, "Display hidden") == 0) {
                g_hidden_took = 1;
                LOGI(TAG, "picture hidden for %lld ms: took Main Screen to pause phone video",
                     now_ms - g_hidden_since_ms);
            } else {
                g_hidden_since_ms = now_ms ? now_ms : 1; /* rate-limit retry */
            }
        }
    }
}

/* Worker: while CarPlay's screen is being asked back (after mirroring or hidden display) or while the display is
 * intentionally hidden, the picture route waits for it (cicplay_rgb_screen_wait) so it does not trip no-picture
 * timeouts; when the wait ends, whether the screen stream is open says if it came back. */
static int g_screen_back_was;
static void screen_back_watch(struct airplay_server *airplay)
{
    int waiting = airplay_screen_back_running(airplay) ||
                  (!g_screen_visible && !g_mirror_live && g_video_ready);
    if (waiting == g_screen_back_was)
        return;
    g_screen_back_was = waiting;
    cicplay_rgb_screen_wait(waiting, !waiting && airplay && airplay_screen_active(airplay));
}

/* A mirroring stream started or ended: the DSP stream is opened anew (video_open: L1's window back to full until the
 * new stream's SPS), with the avcC of whoever owns the picture now. */
static void on_mirror_stream(void *user, int on)
{
    struct session *s = user;
    pthread_mutex_lock(&g_video_lock);
    g_mirror_ready = 0;
    s->mirror_cfg_len = 0;
    g_mirror_live = on;
    gop_clear();
    if (s->video) {
        video_close(s->video);
        s->video = video_open(NULL, NULL);
        if (!s->video)
            LOGE(TAG, "[cicplay.mirror.video] the video backend did not open again: no picture until the route "
                      "is opened again");
        else if (!on && s->video_cfg_len)
            video_configure(s->video, VIDEO_H264, s->video_cfg, s->video_cfg_len);
    }
    pthread_mutex_unlock(&g_video_lock);
    LOGI(TAG, "screen mirroring stream %s: %s", on ? "up" : "ended",
         on ? "its picture replaces CarPlay's" : "CarPlay's picture again (IDR asked)");
    if (!on) {
        g_want_key_frame = 1;
        wake_worker();
    }
}

static void on_mirror_config(void *user, const uint8_t *avcc, size_t len)
{
    struct session *s = user;
    int rc = 0;
    if (len > sizeof(s->mirror_cfg)) {
        LOGE(TAG, "[cicplay.mirror.config] avcC of %lu bytes not taken", (unsigned long)len);
        return;
    }
    pthread_mutex_lock(&g_video_lock);
    memcpy(s->mirror_cfg, avcc, len);
    s->mirror_cfg_len = len;
    gop_clear();              /* frames of the old size: the IDR that follows starts again */
    if (s->video)
        rc = video_configure(s->video, VIDEO_H264, avcc, len);
    pthread_mutex_unlock(&g_video_lock);
    if (rc == 0)
        g_mirror_ready = 1;
}

static void on_mirror_frame(void *user, const uint8_t *data, size_t len)
{
    struct session *s = user;
    pthread_mutex_lock(&g_video_lock);
    gop_add(data, len);
    if (s->video)
        video_frame_length4(s->video, data, len);
    pthread_mutex_unlock(&g_video_lock);
}

/* Always decrypted, also while the route is not ours: the frames since the last IDR are kept for the route's opening
 * (no IDR can be asked of the phone). */
static int on_mirror_wanted(void *user)
{
    (void)user;
    screen_prio(&g_mirror_low);
    return 1;
}

/* The mirroring sound (ap_mirror.c, AAC-ELD): to the media output as one more stream, labelled MIRROR_AUDIO_LABEL
 * (the lowest rank: it takes the output when nobody else has it, e.g. after iOS tore down CarPlay's media 102). */
static void on_mirror_audio_open(void *user, int ct, int sample_rate, int channels, int spf)
{
    struct session *s = user;
    pthread_mutex_lock(&g_audio_lock);
    s->mirror_audio_open = 1;
    s->mirror_audio_rate = sample_rate;
    s->mirror_audio_channels = channels;
    media_open_mirror_audio(s);
    pthread_mutex_unlock(&g_audio_lock);
    LOGI(TAG, "mirroring sound: ct %d, %d Hz, %d ch, %d samples a unit, %s", ct, sample_rate, channels, spf,
         s->mirror_audio ? "to the media output" : "not played until the route is ours");
}

static void on_mirror_audio_packet(void *user, const uint8_t *au, size_t len, unsigned lost)
{
    struct session *s = user;
    pthread_mutex_lock(&g_audio_lock);
    if (s->mirror_audio) {
        if (lost)
            audio_dsp_lost(s->mirror_audio, lost);
        audio_stream_packet(s->mirror_audio, au, len);
    }
    pthread_mutex_unlock(&g_audio_lock);
}

static void on_mirror_audio_close(void *user)
{
    struct session *s = user;
    pthread_mutex_lock(&g_audio_lock);
    s->mirror_audio_open = 0;
    audio_stream_close(s->mirror_audio);   /* what is queued still plays */
    s->mirror_audio = NULL;
    pthread_mutex_unlock(&g_audio_lock);
}

/* A mirroring session completed SETUP #1 (before GET /info and RECORD) or ended: take CarPlay's Main Screen via
 * changeModes while keeping the CarPlay session and Wi-Fi up (the phone then moves its screen to the mirroring
 * receiver), and give it back when mirroring ends (airplay_screen_back: until the phone sets CarPlay's screen stream
 * up again). */
static void on_mirror_session(void *user, int on)
{
    (void)user;
    struct airplay_server *ap;
    pthread_mutex_lock(&g_lock);
    ap = g_airplay;
    g_mirror_session = on ? 1 : 0;
    if (on)
        g_mirror_end_ms = 0;
    pthread_mutex_unlock(&g_lock);
    if (on) {
        if (ap)
            airplay_screen_back_cancel(ap);   /* one still trying from the last mirroring session */
        if (!ap || !airplay_screen_active(ap)) {
            LOGI(TAG, "mirroring session up (CarPlay main screen not active)");
            return;
        }
        if (airplay_take_screen(ap, true, "Screen mirroring") != 0)
            return;
        int waited = 0;
        while (waited < 350 && !g_stop && !g_closed && airplay_screen_active(ap)) {
            struct timespec ts = {0, 10 * 1000 * 1000L};
            nanosleep(&ts, NULL);
            waited += 10;
        }
        LOGI(TAG, "mirroring session up: CarPlay main screen %s after %d ms",
             airplay_screen_active(ap) ? "still open" : "released", waited);
    } else if (ap && !g_stop && !g_closed) {
        if (!g_screen_visible) {
            pthread_mutex_lock(&g_lock);
            g_mirror_end_ms = mono_ms();
            pthread_mutex_unlock(&g_lock);
            LOGI(TAG, "mirroring session ended while display hidden: Main Screen kept taken");
            wake_worker();
            return;
        }
        (void)airplay_screen_back(ap);
        g_want_key_frame = 1;
        wake_worker();
    }
}

/* Starts the mirroring receiver and fills its two Bonjour services. Returns the number of services (0: none). */
static int mirror_start(struct session *s, const struct airplay_config *ac, struct cp_mdns_extra extra[2])
{
    static const struct ap_mirror_callbacks mcb = {
        .session = on_mirror_session,
        .stream = on_mirror_stream,
        .video_config = on_mirror_config,
        .video_frame = on_mirror_frame,
        .video_wanted = on_mirror_wanted,
        .audio_open = on_mirror_audio_open,
        .audio_packet = on_mirror_audio_packet,
        .audio_close = on_mirror_audio_close,
    };
    struct ap_mirror_config mc;
    char name[64];
    snprintf(name, sizeof(name), "%s Mirror", car_name());
    memset(&mc, 0, sizeof(mc));
    mc.name = name;
    mc.storage_dir = CPL_STATE_DIR;
    mc.listen_address = ac->listen_address;
    /* Offer a square 1040x1040 box (above iOS's 720p floor) so 19.5:9 phones fit to 1040x480 in landscape
     * and 480x1040 in portrait (which the DSP rotates 90 deg CCW to 1040x480), filling full 480px height. */
    mc.width_px = ac->width_px >= 1040 ? 1040 : ac->width_px;
    mc.height_px = 1040;
    mc.max_fps = ac->max_fps;
    g_mirror_live = 0;
    g_mirror_ready = 0;
    g_mirror = ap_mirror_start(&mc, &mcb, s);
    if (!g_mirror) {
        LOGE(TAG, "[cicplay.mirror.start] the screen mirroring receiver did not start");
        return 0;
    }
    memset(extra, 0, 2 * sizeof(extra[0]));
    snprintf(extra[0].service, sizeof(extra[0].service), "_airplay");
    snprintf(extra[0].instance, sizeof(extra[0].instance), "%s", ap_mirror_name(g_mirror));
    extra[0].port = (uint16_t)ap_mirror_port(g_mirror);
    extra[0].txt_len = (uint16_t)ap_mirror_txt_airplay(g_mirror, extra[0].txt, sizeof(extra[0].txt));
    snprintf(extra[1].service, sizeof(extra[1].service), "_raop");
    snprintf(extra[1].instance, sizeof(extra[1].instance), "%s", ap_mirror_raop_name(g_mirror));
    extra[1].port = extra[0].port;
    extra[1].txt_len = (uint16_t)ap_mirror_txt_raop(g_mirror, extra[1].txt, sizeof(extra[1].txt));
    LOGI(TAG, "screen mirroring receiver \"%s\" beside CarPlay (port %d)", name,
         ap_mirror_port(g_mirror));
    return 2;
}

static void mirror_stop(void)
{
    struct ap_mirror *m = g_mirror;
    g_mirror = NULL;
    ap_mirror_stop(m);
    g_mirror_live = 0;
    g_mirror_ready = 0;
    pthread_mutex_lock(&g_video_lock);
    gop_clear();
    free(g_gop);
    g_gop = NULL;
    g_gop_cap = 0;
    pthread_mutex_unlock(&g_video_lock);
}

static int audio_index(int type)
{
    int i = type - AIRPLAY_STREAM_MAIN_AUDIO;
    return i >= 0 && i < AUDIO_SLOTS ? i : -1;
}

/* Voice output (FABSDS, FABNavi) or the media output (the DRA300's decoder 3): every alt
 * audio stream (101: prompts, alerts; FABNavi under 0x58, see voice_qnx.c) and main
 * audio (100, FABSDS under 0x31) unless it carries media ("media",
 * "compatibility"), which goes to the media output (LPCM 48 kHz). Main high
 * audio 102 and buffered main audio 103 always go to the media output (LPCM or
 * AAC-LC; offer_codecs says when AAC-LC is offered). */
static int is_voice(int type, const char *audio_type)
{
    if (type == AIRPLAY_STREAM_ALT_AUDIO)
        return 1;
    if (type != AIRPLAY_STREAM_MAIN_AUDIO)
        return 0;
    return !audio_type || (strcmp(audio_type, "media") != 0 && strcmp(audio_type, "compatibility") != 0);
}

/* voice_qnx.h's codec; 0: none of its. */
static int voice_codec(const struct airplay_audio_format *fmt)
{
    return fmt->codec == AIRPLAY_AUDIO_LPCM ? VOICE_LPCM : fmt->codec == AIRPLAY_AUDIO_OPUS ? VOICE_OPUS : 0;
}

static void on_audio_open(void *user, int type, const struct airplay_audio_format *fmt)
{
    struct session *s = user;
    int i = audio_index(type);
    if (i < 0)
        return;
    pthread_mutex_lock(&g_audio_lock);
    struct audio_slot *a = &s->slots[i];
    a->open = 1;
    a->codec = fmt->codec == AIRPLAY_AUDIO_AAC_LC ? AUDIO_AAC_LC :
               fmt->codec == AIRPLAY_AUDIO_OPUS ? AUDIO_OPUS : AUDIO_LPCM;
    a->rate = fmt->sample_rate;
    a->channels = fmt->channels;
    snprintf(a->label, sizeof(a->label), "stream %d %s", type, fmt->audio_type ? fmt->audio_type : "?");
    voice_stream_close(a->vs);     /* a SETUP without TEARDOWN: the old one plays out */
    a->vs = NULL;
    a->voice = is_voice(type, fmt->audio_type);
    if (type == AIRPLAY_STREAM_MAIN_AUDIO) {
        g_telephony_open = fmt->audio_type && strcmp(fmt->audio_type, "telephony") == 0;
        g_alert_open = fmt->audio_type && strcmp(fmt->audio_type, "alert") == 0;
    }
    if (a->voice)
        a->vs = voice_stream_open(type, fmt->audio_type, voice_codec(fmt), fmt->sample_rate, fmt->channels);
    media_open_stream(s, i);       /* closes the DSP stream of a voice slot */
    pthread_mutex_unlock(&g_audio_lock);
}

static void on_audio_packet(void *user, int type, const uint8_t *data, size_t len,
                            uint32_t rtp_timestamp, uint16_t sequence)
{
    struct session *s = user;
    int i = audio_index(type);
    struct voice_stream *vs;
    (void)rtp_timestamp; (void)sequence;
    if (i < 0)
        return;
    pthread_mutex_lock(&g_audio_lock);
    vs = s->slots[i].voice ? s->slots[i].vs : NULL;
    if (s->audio_streams[i])
        audio_stream_packet(s->audio_streams[i], data, len);
    pthread_mutex_unlock(&g_audio_lock);
    /* Outside g_audio_lock (resampling and Opus take a while). Safe: audio_close, the only
     * place vs is closed, runs after this stream's receive thread has ended. */
    if (vs)
        voice_stream_packet(vs, data, len);
}

/* Packets of an AAC-LC (102) or Opus (100, 101) stream that will not come: same thread as on_audio_packet. */
static void on_audio_lost(void *user, int type, unsigned count)
{
    struct session *s = user;
    int i = audio_index(type);
    struct voice_stream *vs;
    if (i < 0)
        return;
    pthread_mutex_lock(&g_audio_lock);
    vs = s->slots[i].voice ? s->slots[i].vs : NULL;
    audio_dsp_lost(s->audio_streams[i], count);
    pthread_mutex_unlock(&g_audio_lock);
    voice_stream_lost(vs, count);  /* outside the lock, as in on_audio_packet */
}

/* A UDP stream's receive thread (ap_audio.c), before each packet is decrypted. A media slot
 * (100 "media"/"compatibility", 102) only feeds audio_streams[i], which exist only while the
 * route is ours (media_close): without the route its packets are dropped undecrypted (LPCM media
 * was ~7 % of the SH4 for the decrypt alone). A voice slot goes to
 * FABSDS route or not, so it is wanted whenever its voice output took it. No lock on this hot
 * path: .voice and .vs are set in on_audio_open before this stream's thread starts and cleared in
 * on_audio_close after it ended (a repeated SETUP closes the old stream first, ap_session.c),
 * and g_route_on is read as on_video_wanted reads it. */
static int on_audio_wanted(void *user, int stream_type)
{
    struct session *s = user;
    int i = audio_index(stream_type);
    if (i < 0)
        return 0;                  /* on_audio_packet drops it too */
    if (s->slots[i].voice)
        return s->slots[i].vs != NULL;
    return g_route_on;
}

/* Buffered audio (103): the phone paused, flushed or seeked. What the DSP
 * ring still holds of it is dropped (audio_dsp_flush). Control or closing
 * thread of the stream. */
static void on_audio_flush(void *user, int type)
{
    struct session *s = user;
    int i = audio_index(type);
    if (i < 0)
        return;
    pthread_mutex_lock(&g_audio_lock);
    audio_dsp_flush(s->audio_streams[i]);
    pthread_mutex_unlock(&g_audio_lock);
}

static void on_audio_close(void *user, int type)
{
    struct session *s = user;
    int i = audio_index(type);
    if (i < 0)
        return;
    pthread_mutex_lock(&g_audio_lock);
    s->slots[i].open = 0;
    if (type == AIRPLAY_STREAM_MAIN_AUDIO) {
        g_telephony_open = 0;
        g_alert_open = 0;
    }
    voice_stream_close(s->slots[i].vs);   /* what is queued still plays */
    s->slots[i].vs = NULL;
    s->slots[i].voice = 0;
    audio_stream_close(s->audio_streams[i]);
    s->audio_streams[i] = NULL;
    pthread_mutex_unlock(&g_audio_lock);
}

/* Capture thread (voice_qnx.c): one microphone packet to the phone. */
static int mic_sink(const uint8_t *payload, size_t len, int samples)
{
    int rc = -1;
    pthread_mutex_lock(&g_lock);
    if (g_airplay)
        rc = airplay_mic_send(g_airplay, payload, len, samples);
    pthread_mutex_unlock(&g_lock);
    return rc;
}

/* Control thread: the phone opened the uplink of a telephony or Siri stream
 * (ap_audio.c setup_mic), in that stream's format. Returns at once. */
static void on_mic_open(void *user, const struct airplay_audio_format *fmt)
{
    (void)user;
    if (!voice_codec(fmt)) {
        LOGW(TAG, "microphone in AAC not sent: no encoder (ap_info does not offer it)");
        return;
    }
    voice_mic_open(voice_codec(fmt), fmt->sample_rate, fmt->channels,
                   fmt->audio_type && strcmp(fmt->audio_type, "telephony") == 0, mic_sink);
}

static void on_mic_close(void *user)
{
    (void)user;
    voice_mic_close();
}

static void on_iap_tunnel(void *user, struct cp_stream *stream)
{
    struct iap2_client *iap;
    int wl;
    (void)user;
    pthread_mutex_lock(&g_lock);
    wl = g_wireless_mode;
    iap = g_iap2;
    pthread_mutex_unlock(&g_lock);
    if (wl && iap) {
        if (iap2_attach_tunnel(iap, stream) != 0) {
            LOGW(TAG, "iap2_attach_tunnel failed: closing tunnel stream");
            stream->close(stream);
        }
        return;
    }
    /* Wired iAP2 stays on USB; the tunnel is a wireless-only path. */
    stream->close(stream);
}

static void on_session_state(void *user, enum airplay_state state)
{
    static const char *const names[] = {CPL_MSG_STATE_WAITING, CPL_MSG_STATE_CONNECTED,
                                        CPL_MSG_STATE_VERIFIED, CPL_MSG_STATE_SETTING_UP,
                                        CPL_MSG_STATE_RUNNING, CPL_MSG_STATE_DISCONNECTED};
    (void)user;
    g_state = state;
    if (state != AIRPLAY_STATE_LISTENING) {
        g_start_sent_ms = 0;   /* the phone came: no connect timeout while it stays */
        g_phone_came = 1;
    } else if (g_phone_came) {
        g_start_sent_ms = mono_ms();   /* it left: it has AIRPLAY_CONNECT_MS to come back */
        LOGI(TAG, "the iPhone left AirPlay: the session ends unless it connects again within %d s",
             AIRPLAY_CONNECT_MS / 1000);
    }
    if (state != AIRPLAY_STATE_ACTIVE)
        g_video_ready = 0;
    if (state == AIRPLAY_STATE_DISCONNECTED) {
        g_call_mode = 0;
        g_telephony_open = 0;
        g_alert_open = 0;
    }
    status(names[state]);
}

static void on_phone_call(void *user, bool active)
{
    int v = active ? 1 : 0;
    (void)user;
    if (v != g_call_mode) {
        g_call_mode = v;
        LOGI(TAG, "phone call mode -> %d", v);
    }
}

static void on_command(void *user, const char *type, const char *params)
{
    (void)user;
    LOGI(TAG, "phone command \"%s\" %s", type, params ? params : "");
    if (type && strcmp(type, "requestUI") == 0) {
        pthread_mutex_lock(&g_lock);
        g_request_ui = 1;
        pthread_mutex_unlock(&g_lock);
        LOGI(TAG, "phone requested car UI (OEM exit icon)");
    } else if (type && strcmp(type, "disableBluetooth") == 0) {
        LOGI(TAG, "phone sent disableBluetooth: dropping BT bootstrap link");
        g_bt_drop_req = 1;
        wake_worker();
    }
}

static void on_teardown_all(void *user)
{
    (void)user;
    pthread_mutex_lock(&g_lock);
    if (g_wireless_mode && g_wireless && g_bt_peer[0])
        cp_wireless_mark_manual_disconnect(g_wireless, g_bt_peer);
    pthread_mutex_unlock(&g_lock);
    LOGI(TAG, "phone sent TEARDOWN (all streams)");
}

/* ---------------- iAP2 callbacks ---------------- */

static void on_iap2_stage(void *user, enum iap2_link link, enum iap2_stage stage)
{
    (void)user;
    LOGI(TAG, "iap2[%d]: %s", (int)link, iap2_stage_name(stage));
    if (stage == IAP2_STAGE_CARPLAY_START_SENT && !g_start_sent_ms)
        g_start_sent_ms = mono_ms();
    if (link == IAP2_LINK_TUNNEL && stage == IAP2_STAGE_SUBSCRIBED) {
        LOGI(TAG, "wireless iAP2 tunnel subscribed: dropping BT bootstrap link");
        g_bt_drop_req = 1;
        wake_worker();
    }
}

static void on_iap2_closed(void *user, enum iap2_link link, enum iap2_close_reason reason,
                           const char *detail)
{
    (void)user;
    LOGI(TAG, "iap2[%d] closed: %s (%s)", (int)link, iap2_close_reason_name(reason), detail);
    cpl_meta_link_closed(link);
    if (link == IAP2_LINK_USB) {
        pthread_mutex_lock(&g_lock);
        snprintf(g_result, sizeof(g_result), "%s", CPL_MSG_RESULT_IAP2_ENDED); /* the reason: logged above */
        pthread_mutex_unlock(&g_lock);
        g_closed = 1;
    }
}

/* ---------------- Wireless transport callbacks ---------------- */

static void on_wl_rfcomm_ready(void *user, struct cp_stream *stream, const char *peer_mac)
{
    struct cp_stream *old = NULL;
    (void)user;
    pthread_mutex_lock(&g_lock);
    old = g_pending_bt_stream;
    g_pending_bt_stream = stream;
    snprintf(g_bt_peer, sizeof(g_bt_peer), "%s", peer_mac ? peer_mac : "");
    g_bt_waits_sta = 1;
    pthread_mutex_unlock(&g_lock);
    if (old)
        old->close(old);
    LOGI(TAG, "wireless BT RFCOMM ready");
    status(CPL_MSG_WL_BT_CONNECTED);
    wake_worker();
}

static void on_wl_rfcomm_closed(void *user, const char *peer_mac)
{
    (void)user;
    (void)peer_mac;
    LOGI(TAG, "wireless BT RFCOMM closed");
}

static void on_wl_sta_authorized(void *user, const uint8_t sta_mac[6])
{
    (void)user;
    LOGI(TAG, "wireless STA authorized on 5 GHz AP");
    pthread_mutex_lock(&g_lock);
    if (!g_sta_here || !g_sta_fresh || memcmp(g_sta, sta_mac, 6) != 0)
        g_sta_fresh = g_bt_waits_sta;
    memcpy(g_sta, sta_mac, 6);
    g_sta_here = 1;
    g_bt_waits_sta = 0;
    pthread_mutex_unlock(&g_lock);
    status(CPL_MSG_WL_JOINED);
}

static void on_wl_sta_disconnected(void *user, const uint8_t sta_mac[6], int why)
{
    (void)user;
    LOGI(TAG, "wireless STA disconnected (%s)", ap_sta_gone_text(why));
    pthread_mutex_lock(&g_lock);
    if (memcmp(g_sta, sta_mac, 6) == 0)
        g_sta_here = 0;
    pthread_mutex_unlock(&g_lock);
}

/* Connected to AirPlay, whatever the stage. */
static int on_wl_airplay_came(void *user)
{
    (void)user;
    return g_state != AIRPLAY_STATE_LISTENING && g_state != AIRPLAY_STATE_DISCONNECTED;
}

/* The phone AirPlay runs with, by its Bluetooth address ("": not known). owner is kept while it runs; used: whether it
 * has been noted as the last one used. */
/* "aa:bb:..." to 6 bytes, 0; -1 if it is not an address. */
static int mac_bytes(const char *s, uint8_t out[6])
{
    unsigned b[6];
    if (!s || sscanf(s, "%2x:%2x:%2x:%2x:%2x:%2x", &b[0], &b[1], &b[2], &b[3], &b[4], &b[5]) != 6)
        return -1;
    for (int i = 0; i < 6; i++)
        out[i] = (uint8_t)b[i];
    return 0;
}

static void on_phone_ids(void *user, const char *bluetooth, const char *wifi)
{
    uint8_t bt[6], st[6];
    (void)user;
    int has_bt = mac_bytes(bluetooth, bt) == 0, has_wifi = mac_bytes(wifi, st) == 0;
    pthread_mutex_lock(&g_lock);
    g_said_bt[0] = '\0';
    if (has_bt) /* written as bt_stack writes it, so that the two compare */
        snprintf(g_said_bt, sizeof(g_said_bt), "%02X:%02X:%02X:%02X:%02X:%02X", bt[0], bt[1], bt[2], bt[3], bt[4], bt[5]);
    memcpy(g_said_wifi, st, 6);
    g_said_has_wifi = has_bt && has_wifi;
    pthread_mutex_unlock(&g_lock);
}

static void phones_tick(struct cp_wireless *w, char owner[18], int *used)
{
    char peer[24], said[18], by_wifi[18] = "";
    uint8_t sta[6], said_wifi[6];
    int here, fresh, said_has_wifi;
    if (!on_wl_airplay_came(NULL)) {
        owner[0] = '\0';
        *used = 0;
        pthread_mutex_lock(&g_lock);
        g_said_bt[0] = '\0';
        g_said_has_wifi = 0;
        pthread_mutex_unlock(&g_lock);
        cp_wireless_phones(w, NULL);
        return;
    }
    pthread_mutex_lock(&g_lock);
    snprintf(peer, sizeof(peer), "%s", g_bt_peer);
    snprintf(said, sizeof(said), "%s", g_said_bt);
    memcpy(said_wifi, g_said_wifi, 6);
    said_has_wifi = g_said_has_wifi;
    memcpy(sta, g_sta, 6);
    here = g_sta_here;
    fresh = here && g_sta_fresh && peer[0];
    pthread_mutex_unlock(&g_lock);
    if (said[0] && strcmp(owner, said) != 0) {
        LOGI(TAG, "the phone gave its addresses in AirPlay's SETUP");
        snprintf(owner, 18, "%s", said);
    } else if (!owner[0]) { /* until its SETUP: a guess */
        if (here && !fresh)
            (void)cp_wireless_phone_by_wifi(w, sta, by_wifi);
        snprintf(owner, 18, "%s", by_wifi[0] ? by_wifi : peer);
    }
    cp_wireless_phones(w, owner[0] ? owner : NULL);
    if (!*used && owner[0] && g_state == AIRPLAY_STATE_ACTIVE) {
        *used = 1;
        cp_wireless_phone_used(w, owner, said_has_wifi ? said_wifi : fresh && strcmp(owner, peer) == 0 ? sta : NULL);
    }
}

static void on_wl_progress(void *user, const char *text)
{
    (void)user;
    status(text);
}

static void on_wl_ctrl_unpublished(void *user)
{
    (void)user;
    g_recall_unpublished = 1;
    wake_worker();
}

/* The worker's side of calling the phone back (g_recall_*). */
struct recall_state {
    char last[18];   /* the phone CarPlay ran with last ("": not known) */
    int came_was, mirror_was, off_was;
    int due;         /* a call is wanted once nothing stands in its way */
};

static void recall_tick(struct cp_wireless *w, const char *owner, struct recall_state *r)
{
    int came = on_wl_airplay_came(NULL), mirror = g_mirror_session, off = g_recall_off;
    if (owner[0])
        snprintf(r->last, sizeof(r->last), "%s", owner);
    if (r->came_was && !came) {
        r->due = 1;
        LOGI(TAG, "the iPhone left CarPlay: it is called back over Bluetooth%s", mirror ? " once screen mirroring ends"
                                                                              : off ? " once allowed" : "");
    }
    if (r->mirror_was && !mirror && !came && g_phone_came)
        r->due = 1;   /* the mirroring it left CarPlay for has ended, or it walked off while mirroring */
    if (g_recall_unpublished) {
        g_recall_unpublished = 0;
        if (!came) {
            r->due = 1;
            LOGI(TAG, "the iPhone is on our Wi-Fi without CarPlay: it is called over Bluetooth");
        }
    }
    if (came)
        r->due = 0;
    r->came_was = came;
    r->mirror_was = mirror;
    if (off != r->off_was) {
        r->off_was = off;
        cp_wireless_recall_hold(w, off);
    }
    if (g_recall_now) {   /* Connect pressed while waiting: a phone disconnected by hand too, mirroring or not */
        g_recall_now = 0;
        r->due = 0;
        if (!came)
            (void)cp_wireless_recall(w, r->last, 1);
    } else if (r->due && !off && !mirror) {
        r->due = 0;
        (void)cp_wireless_recall(w, r->last, 0);
    }
}

static void on_location_wanted(void *user, int wanted)
{
    (void)user;
    pthread_mutex_lock(&g_lock);
    if (wanted && !g_location_wanted)
        g_loc_wanted_ms = mono_ms();
    g_location_wanted = wanted;
    g_loc_logged_flags = ~0u;
    pthread_mutex_unlock(&g_lock);
    LOGI(TAG, "phone %s the car's position", wanted ? "wants" : "no longer wants");
}

/* ---------------- CIC position -> NMEA ---------------- */
static unsigned nmea_sum(const char *s)
{
    unsigned c = 0;
    for (; *s; s++)
        c ^= (unsigned char)*s;
    return c;
}

/* Latitude and longitude come from the CIC in units of 1/2^32 of a full circle (a signed 32-bit number wraps at 180
 * degrees), and from the GPS receiver's record in millionths of a degree. */
#define CIC_UNITS_PER_CIRCLE 4294967296LL /* 2^32 */
#define UDEG_PER_CIRCLE 360000000LL       /* 360 degrees */

static double cic_to_deg(int cic)
{
    return (double)cic * 360.0 / (double)CIC_UNITS_PER_CIRCLE;
}

static int udeg_to_cic(int udeg)
{
    /* through unsigned: +180 degrees is 2^31, which wraps to -180 degrees */
    return (int)(unsigned)((long long)udeg * CIC_UNITS_PER_CIRCLE / UDEG_PER_CIRCLE);
}

/* A GPS time for the positions' clock (g_lock held). 1 if it was taken. */
static int gps_time_take(const struct gps_utc *u)
{
    enum gps_time_set r = gps_clock_set(&g_gps_clock, u, mono_ms());
    if (r == GPS_TIME_ROLLED && !g_gps_rolled_logged) {
        g_gps_rolled_logged = 1;
        LOGI(TAG, "[cicplay.gps.rollover] the GPS receiver's date %04d-%02d-%02d is 1024 weeks early: corrected",
             u->year, u->month, u->day);
    }
    return r != GPS_TIME_BAD;
}

/* CIC units: signed 32-bit, 2^32 = 360 degrees. Sends GPGGA + GPRMC, which
 * is what iap2_send_location takes. Optional fields (altitude, speed, course,
 * HDOP) are formatted when their CPL_LOC_HAS_* flag is set and in range;
 * otherwise defaults are used. The time is the position's own GPS UTC, else
 * the last GPS time carried on; without either the position is not sent (the
 * CIC's clock holds local time and can be wrong altogether). */
static void send_location(const struct cpl_location *loc)
{
    struct gps_utc u = {loc->year, loc->month, loc->day, loc->hour, loc->minute, loc->second};
    int own_time = (loc->flags & CPL_LOC_HAS_UTC) && gps_time_take(&u);
    if (!gps_clock_get(&g_gps_clock, mono_ms(), &u)) {
        if (!g_loc_untimed)
            LOGI(TAG, "[cicplay.gps.no_time] no GPS time since the CIC started: no position for the phone until there is one");
        g_loc_untimed = 1;
        return;
    }

    double la = cic_to_deg(loc->lat);
    double lo = cic_to_deg(loc->lon);
    char ns = la < 0 ? 'S' : 'N', ew = lo < 0 ? 'W' : 'E';
    if (la < 0) la = -la;
    if (lo < 0) lo = -lo;
    int lad = (int)la, lod = (int)lo;
    double lam = (la - lad) * 60.0, lom = (lo - lod) * 60.0;
    if (lam >= 59.99995) { lad++; lam = 0.0; }
    if (lom >= 59.99995) { lod++; lom = 0.0; }

    double hdop = 1.0;
    if ((loc->flags & CPL_LOC_HAS_HDOP) && loc->hdop_x10 > 0 && loc->hdop_x10 <= 999)
        hdop = (double)loc->hdop_x10 / 10.0;

    double alt_m = 0.0;
    if (loc->flags & CPL_LOC_HAS_ALT)
        alt_m = (double)loc->alt_m;

    double speed_kt = 0.0;
    if ((loc->flags & CPL_LOC_HAS_SPEED) && loc->speed_cm_s >= 0)
        speed_kt = (double)loc->speed_cm_s * (0.01 * 3600.0 / 1852.0);

    char course_str[16];
    course_str[0] = '\0';
    int has_course = (loc->flags & CPL_LOC_HAS_COURSE) &&
                     loc->course_cdeg >= 0 && loc->course_cdeg < 36000;
    if (has_course) {
        double course_deg = (double)loc->course_cdeg * 0.01;
        if (course_deg >= 359.95)
            course_deg = 0.0;
        snprintf(course_str, sizeof(course_str), "%.1f", course_deg);
    }

    char gga[128], rmc[128], nmea[300];
    int ng = snprintf(gga, sizeof(gga),
                      "GPGGA,%02d%02d%02d.00,%02d%07.4f,%c,%03d%07.4f,%c,1,08,%.1f,%.1f,M,0.0,M,,",
                      u.hour, u.minute, u.second, lad, lam, ns, lod, lom, ew, hdop, alt_m);
    int nr = snprintf(rmc, sizeof(rmc),
                      "GPRMC,%02d%02d%02d.00,A,%02d%07.4f,%c,%03d%07.4f,%c,%.1f,%s,%02d%02d%02d,,",
                      u.hour, u.minute, u.second, lad, lam, ns, lod, lom, ew, speed_kt, course_str,
                      u.day, u.month, u.year % 100);
    if (ng < 0 || (size_t)ng >= sizeof(gga) || nr < 0 || (size_t)nr >= sizeof(rmc)) {
        LOGW(TAG, "location NMEA format failed (gga=%d rmc=%d)", ng, nr);
        return;
    }
    int nn = snprintf(nmea, sizeof(nmea), "$%s*%02X\r\n$%s*%02X\r\n",
                      gga, nmea_sum(gga), rmc, nmea_sum(rmc));
    if (nn < 0 || (size_t)nn >= sizeof(nmea)) {
        LOGW(TAG, "location NMEA packet format failed (%d)", nn);
        return;
    }

    unsigned ext = (loc->flags & (CPL_LOC_HAS_ALT | CPL_LOC_HAS_SPEED | CPL_LOC_HAS_COURSE)) |
                   (own_time ? CPL_LOC_HAS_UTC : 0);
    if (ext != g_loc_logged_flags) {
        g_loc_logged_flags = ext;
        LOGI(TAG, "location fix: flags=0x%x alt=%.1f m speed=%.1f kt course=%s%s hdop=%.1f utc=%s",
             loc->flags, alt_m, speed_kt, has_course ? course_str : "none",
             has_course ? " deg" : "", hdop, own_time ? "gps" : "held");
    }

    iap2_send_location(g_iap2, nmea);
}

/* Plugin: 1 dark, 0 light. The session loop tells the phone; a later session is told at its start. */
static volatile int g_night = -1;
void cicplay_night(int night)
{
    g_night = night;
    wake_worker();
}

/* ---------------- input queue (plugin -> phone) ---------------- */
struct input_event {
    int kind, a, b;
    struct cpl_location loc;
    uint64_t at_us;            /* CLOCK_MONOTONIC when cicplay_input took it: the knob latency's start */
};
#define INPUT_QUEUE 32
static pthread_mutex_t g_inq_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t g_inq_cond = PTHREAD_COND_INITIALIZER;
static struct input_event g_inq[INPUT_QUEUE];
static unsigned g_inq_head = 0, g_inq_tail = 0;
static int g_inq_run = 0;                  /* the input thread takes events */
/* A tilt release that found the queue full: sent when the queue has come to g_inq_rest_at, its
 * place among the events. One is enough: before a second one a new tilt was taken after it. */
static int g_inq_rest = 0;
static unsigned g_inq_rest_at = 0;
/* The last position from HmiMain in this session (at 0: none), under g_inq_lock. */
static struct cpl_location g_loc_in;
static long long g_loc_in_ms;
/* CPL_LOC_ALIGN: how far the car's navigation is from the GPS receiver, and the receiver's last altitude. Kept from session
 * to session: one that starts underground goes on with them. Under g_inq_lock. */
static struct nav_align g_nav_align;
static int g_nav_alt_have, g_nav_alt_m;

static const char *request_ui_url(int target)
{
    if (target == CPL_UI_MAPS)
        return "maps:";
    if (target == CPL_UI_NOW_PLAYING)
        return "nowplaying:";
    if (target == CPL_UI_PHONE)
        return "mobilephone:";
    if (target == CPL_UI_MUSIC)
        return "music:";
    return NULL;
}

static void input_send(const struct input_event *e)
{
    pthread_mutex_lock(&g_lock);
    if (e->kind == CICPLAY_IN_LOCATION) {
        if (g_iap2 && g_location_wanted)
            send_location(&e->loc);
    } else if (g_airplay) {
        static unsigned logged;   /* log the first several inputs and any error for diagnosis */
        int rc = 0;
        if (e->kind == CICPLAY_IN_KNOB)
            rc = airplay_knob(g_airplay, e->a < -127 ? -127 : e->a > 127 ? 127 : e->a);
        else if (e->kind == CICPLAY_IN_TILT)
            rc = airplay_tilt(g_airplay, e->a * 127, e->b * 127);   /* logs every one */
        else if (e->kind == CICPLAY_IN_BUTTON)
            rc = airplay_button(g_airplay, (enum airplay_button)e->a, e->b != 0);
        else if (e->kind == CICPLAY_IN_REQUEST_UI) {
            const char *url = request_ui_url(e->a);
            rc = url ? airplay_request_ui(g_airplay, url) : -1;
            LOGI(TAG, "requestUI a=%d url=%s -> rc %d (state %d)", e->a, url ? url : "?", rc,
                 (int)g_state);
        }
        if (logged++ < 20 || rc != 0)
            LOGI(TAG, "input kind %d a=%d b=%d -> rc %d (state %d)", e->kind, e->a, e->b, rc,
                 (int)g_state);
        /* Inputs that change the phone's screen start a knob-latency sample (input_latency.h):
         * knob steps, tilts (not their release), button presses (not releases), requestUI. */
        if (rc == 0 && e->at_us &&
            ((e->kind == CICPLAY_IN_KNOB && e->a) || (e->kind == CICPLAY_IN_TILT && (e->a || e->b)) ||
             (e->kind == CICPLAY_IN_BUTTON && e->b) || e->kind == CICPLAY_IN_REQUEST_UI))
            il_input(e->at_us);
    } else {
        LOGW(TAG, "input kind %d dropped: no AirPlay session", e->kind);
    }
    pthread_mutex_unlock(&g_lock);
}

static void *input_thread(void *arg)
{
    (void)arg;
    pthread_mutex_lock(&g_inq_lock);
    for (;;) {
        while (g_inq_run && g_inq_head == g_inq_tail && !g_inq_rest)
            pthread_cond_wait(&g_inq_cond, &g_inq_lock);
        if (!g_inq_run)
            break;
        struct input_event e;
        memset(&e, 0, sizeof(e));
        e.kind = CICPLAY_IN_TILT;
        int late = g_inq_rest && g_inq_tail == g_inq_rest_at;
        if (late)
            g_inq_rest = 0;
        else
            e = g_inq[g_inq_tail++ % INPUT_QUEUE];
        pthread_mutex_unlock(&g_inq_lock);
        if (late)
            LOGW(TAG, "tilt release found the queue full: sent after it");
        input_send(&e);
        pthread_mutex_lock(&g_inq_lock);
    }
    pthread_mutex_unlock(&g_inq_lock);
    return NULL;
}

static int input_start(pthread_t *t)
{
    pthread_mutex_lock(&g_lock);
    g_loc_logged_flags = ~0u;
    pthread_mutex_unlock(&g_lock);
    pthread_mutex_lock(&g_inq_lock);
    g_inq_head = g_inq_tail = 0;
    g_inq_rest = 0;
    g_loc_in_ms = 0;
    g_inq_run = 1;
    pthread_mutex_unlock(&g_inq_lock);
    if (pthread_create(t, NULL, input_thread, NULL) != 0) {
        g_inq_run = 0;
        LOGE(TAG, "input thread did not start: iDrive input is off");
        return -1;
    }
    return 0;
}

static void input_stop(pthread_t t)
{
    pthread_mutex_lock(&g_inq_lock);
    g_inq_run = 0;
    pthread_cond_signal(&g_inq_cond);
    pthread_mutex_unlock(&g_inq_lock);
    pthread_join(t, NULL);
}

/* ---------------- positions HmiMain does not give ---------------- */
/* g_inq_lock held. 1 if loc can go to the phone: a CPL_LOC_ALIGN position only once the GPS receiver has been compared. */
static int location_align(struct cpl_location *loc)
{
    if (!(loc->flags & CPL_LOC_ALIGN))
        return 1;
    if (!g_nav_align.have)
        return 0;
    nav_align_apply(&g_nav_align, &loc->lat, &loc->lon);
    if (g_nav_alt_have) {
        loc->alt_m = g_nav_alt_m;
        loc->flags |= CPL_LOC_HAS_ALT;
    }
    return 1;
}

static int location_queue(const struct cpl_location *loc, int from_hmi)
{
    struct cpl_location out;
    int rc = -1;
    if (!loc)
        return -1;
    out = *loc;
    pthread_mutex_lock(&g_inq_lock);
    if (g_inq_run && from_hmi) {
        g_loc_in = *loc;
        g_loc_in_ms = mono_ms();
    }
    if (g_inq_run && !location_align(&out)) {
        rc = 0;                /* taken, for gps_tick to compare */
    } else if (g_inq_run && g_inq_head - g_inq_tail < INPUT_QUEUE) {
        struct input_event *e = &g_inq[g_inq_head % INPUT_QUEUE];
        memset(e, 0, sizeof(*e));
        e->kind = CICPLAY_IN_LOCATION;
        e->loc = out;
        g_inq_head++;
        pthread_cond_signal(&g_inq_cond);
        rc = 0;
    }
    pthread_mutex_unlock(&g_inq_lock);
    return rc;
}

/* Below this speed a car counts as stopped and a satellite course is not used (1.5 m/s, as in the plugin). */
#define LOC_SLOW_CM_S 150
#define LOC_EVERY_MS 900       /* the worker turns every 200 or 500 ms: about once a second */
#define NDR_POSITION_MS 15000  /* the phone has waited this long and HmiMain gave no position: ndr's is used */
#define NAV_PAIR_MS 1500       /* a moving car's position is compared with a record this much later at most */
#define NAV_SILENT_MS 3000     /* the navigation gives a moving car's position more often than this */
#define NAV_HDOP_X10 50        /* a fix worse than this says nothing about the navigation's position */
#define NAV_SPEED_CM_S 500     /* nor one whose speed is this far off: a receiver that holds its last fix in a tunnel */

struct gps_tick {
    long long read_ms, repeat_ms;
    long long silent_in_ms;    /* the navigation's last position, when the car drove on without a new one */
    int seen, time_logged, position_logged;
    uint32_t stamp;
};

/* A fresh record beside the navigation's last position (in, of in_ms). */
static void nav_learn(const struct cpl_location *in, long long in_ms, const struct ndr_gps *g, long long now)
{
    int standing = in->speed_cm_s < LOC_SLOW_CM_S && g->speed_cm_s < LOC_SLOW_CM_S;
    int metres = 0;
    enum nav_align_event ev = NAV_ALIGN_NONE;
    if (g->hdop_x10 > NAV_HDOP_X10 || abs(in->speed_cm_s - g->speed_cm_s) > NAV_SPEED_CM_S ||
        (!standing && now - in_ms > NAV_PAIR_MS))
        return;
    pthread_mutex_lock(&g_inq_lock);
    if (g->fix == 3) {
        g_nav_alt_have = 1;
        g_nav_alt_m = g->alt_dm / 10;
    }
    /* parked, the receiver wanders and the navigation does not: the average is left as it is */
    if (!standing || !g_nav_align.have || g_nav_align.samples < NAV_ALIGN_SAMPLES)
        ev = nav_align_learn(&g_nav_align, in->lat, in->lon, udeg_to_cic(g->lat_udeg), udeg_to_cic(g->lon_udeg),
                             &metres);
    pthread_mutex_unlock(&g_inq_lock);
    if (ev == NAV_ALIGN_KNOWN)
        LOGI(TAG, "[cicplay.gps.nav_position] the car's navigation gives the position, %d m from the GPS receiver's: "
             "that is taken off", metres);
    else if (ev == NAV_ALIGN_LOST)
        LOGW(TAG, "[cicplay.gps.nav_far] the car's navigation is %d m from the GPS receiver: its position is not used",
             metres);
}

/* Worker, every turn. While the phone wants positions, reads ndr's GPS record (ndr_gps.h) for what HmiMain does not
 * give: the time, on CICs whose positions come without one, until the clock has it; what the Asian navigation's position
 * is aligned to (CPL_LOC_ALIGN); and the position itself where HmiMain gives none in the session or the navigation's
 * cannot be used. Also repeats a position that HmiMain only sends when it changes (CPL_LOC_REPEAT), while the car
 * stands. */
static void gps_tick(struct gps_tick *t, long long now)
{
    pthread_mutex_lock(&g_lock);
    int wanted = g_location_wanted && g_iap2;
    long long since = g_loc_wanted_ms;
    int need_time = g_loc_untimed && !g_gps_clock.have;
    pthread_mutex_unlock(&g_lock);
    pthread_mutex_lock(&g_inq_lock);
    long long in_ms = g_loc_in_ms;
    struct cpl_location loc = g_loc_in;
    pthread_mutex_unlock(&g_inq_lock);

    if (wanted && in_ms && (loc.flags & CPL_LOC_REPEAT) && loc.speed_cm_s < LOC_SLOW_CM_S &&
        in_ms != t->silent_in_ms && now - in_ms >= LOC_EVERY_MS && now - t->repeat_ms >= LOC_EVERY_MS) {
        t->repeat_ms = now;
        location_queue(&loc, 0);
    }
    int align = in_ms && (loc.flags & CPL_LOC_ALIGN);
    int need_position = !in_ms && now - since >= NDR_POSITION_MS;
    if (!wanted || !(need_time || need_position || align)) {
        ndr_gps_close();
        t->seen = 0;
        return;
    }
    if (now - t->read_ms < LOC_EVERY_MS)
        return;
    t->read_ms = now;
    struct ndr_gps g;
    if (!ndr_gps_read(&g)) {
        t->seen = 0;
        return;
    }
    /* The record stays when the receiver stops: only one that has changed since the last turn is of now. */
    int fresh = t->seen && g.stamp != t->stamp;
    t->seen = 1;
    t->stamp = g.stamp;
    if (!fresh || g.fix < 2)
        return;
    pthread_mutex_lock(&g_lock);
    int timed = gps_time_take(&g.utc);
    pthread_mutex_unlock(&g_lock);
    if (!t->time_logged) {
        t->time_logged = 1;
        LOGI(TAG, "[cicplay.gps.ndr_time] GPS time from ndr: fix=%d date=%04d-%02d-%02d %s", g.fix, g.utc.year,
             g.utc.month, g.utc.day, timed ? "taken" : "not usable");
    }
    if (align) {
        nav_learn(&loc, in_ms, &g, now);
        if (now - in_ms >= NAV_SILENT_MS && g.speed_cm_s >= LOC_SLOW_CM_S)
            t->silent_in_ms = in_ms;
        pthread_mutex_lock(&g_inq_lock);
        need_position = !g_nav_align.have || in_ms == t->silent_in_ms;
        pthread_mutex_unlock(&g_inq_lock);
    }
    if (!need_position)
        return;
    memset(&loc, 0, sizeof(loc));
    loc.lat = udeg_to_cic(g.lat_udeg);
    loc.lon = udeg_to_cic(g.lon_udeg);
    loc.speed_cm_s = g.speed_cm_s;
    loc.flags = CPL_LOC_HAS_SPEED;
    if (g.speed_cm_s >= LOC_SLOW_CM_S) {
        loc.course_cdeg = g.course_cdeg;
        loc.flags |= CPL_LOC_HAS_COURSE;
    }
    if (g.hdop_x10 > 0) {
        loc.hdop_x10 = g.hdop_x10;
        loc.flags |= CPL_LOC_HAS_HDOP;
    }
    if (g.fix == 3) {
        loc.alt_m = g.alt_dm / 10;
        loc.flags |= CPL_LOC_HAS_ALT;
    }
    if (!t->position_logged) {
        t->position_logged = 1;
        LOGI(TAG, "[cicplay.gps.ndr_position] %s: the GPS receiver's position is sent (no dead reckoning)",
             align ? "the car's navigation gives no position to use" : "no position from HmiMain for 15 s");
    }
    location_queue(&loc, 0);
}

/* ---------------- SH4 load (timing line) ---------------- */
/* CPU of the whole system (procnto's idle thread, pid 1 tid 1: one CPU on the
 * SH7785) and of this process (HmiMain), every CPU_WINDOW_MS while the
 * session runs. Our receive threads log their own share in their timing
 * lines. How finely QNX 6.3 accounts thread time (per tick or exactly) was
 * not checked: take short windows with care. */
#define CPU_WINDOW_MS 5000
struct cpu_mark {
    long long at_ns, idle_ns, proc_ns;
};

static long long clock_ns(clockid_t id)
{
    struct timespec t;
    if (clock_gettime(id, &t) != 0)
        return -1;
    return (long long)t.tv_sec * 1000000000LL + t.tv_nsec;
}

static void cpu_read(struct cpu_mark *m)
{
    m->at_ns = clock_ns(CLOCK_MONOTONIC);
    m->idle_ns = -1;
#ifdef __QNXNTO__
    {
        static int idle_id = -2;
        if (idle_id == -2)
            idle_id = ClockId(1, 1);
        if (idle_id != -1)
            m->idle_ns = clock_ns((clockid_t)idle_id);
    }
#endif
#ifdef CLOCK_PROCESS_CPUTIME_ID
    m->proc_ns = clock_ns(CLOCK_PROCESS_CPUTIME_ID);
#else
    m->proc_ns = -1;
#endif
}

static void cpu_log(const struct cpu_mark *a, const struct cpu_mark *b)
{
    double span = (double)(b->at_ns - a->at_ns);
    char idle[48] = "idle n/a", proc[48] = "n/a";
    if (span <= 0)
        return;
    if (a->idle_ns >= 0 && b->idle_ns >= 0)
        snprintf(idle, sizeof(idle), "busy %.1f%% (idle %.1f%%)",
                 100.0 - 100.0 * (double)(b->idle_ns - a->idle_ns) / span,
                 100.0 * (double)(b->idle_ns - a->idle_ns) / span);
    if (a->proc_ns >= 0 && b->proc_ns >= 0)
        snprintf(proc, sizeof(proc), "%.1f%%", 100.0 * (double)(b->proc_ns - a->proc_ns) / span);
    LOGI(TAG, "timing cpu %.1f s: SH4 %s, HmiMain process %s", span / 1e9, idle, proc);
}

/* ---------------- worker ---------------- */
int cicplay_stopping(void);
static void on_usb_restart(int up);
static void *worker(void *arg)
{
    struct session s;
    struct usb_iphone usb;
    struct cp_mfi *mfi = NULL;
    struct cp_rtl_qnx *rtl_qnx = NULL;
    struct cp_wireless *wireless_ctx = NULL;
    struct iap2_client *iap2 = NULL;
    int usb_open = 0, input_running = 0, wireless = 0;
    int end = CICPLAY_END_NONE;   /* why it ends, where the loop or a start step knows it (cicplay_last_end) */
    pthread_t input_tid;
    sigset_t set;
    (void)arg;
    memset(&s, 0, sizeof(s));
    memset(&usb, 0, sizeof(usb));

    /* HmiMain's signal dispositions are not ours to change, so block SIGPIPE
     * here instead: every thread started below inherits the mask, and a write
     * to a closed pipe or socket fails with EPIPE instead of killing HmiMain.
     * (lwIP's sockets raise none.) */
    sigemptyset(&set);
    sigaddset(&set, SIGPIPE);
    pthread_sigmask(SIG_BLOCK, &set, NULL);

    log_setup();
    LOGI(TAG, "=== libcicplay " CPL_VERSION " ===");
    g_start_sent_ms = 0;
    g_dongle_lost = 0;
    g_last_end = CICPLAY_END_NONE;
    g_phone_came = 0;
    g_video_need_idr = 0;
    g_mirror_session = 0;
    hidden_screen_reset();
    pthread_mutex_lock(&g_lock);
    g_location_wanted = 0;
    g_loc_logged_flags = ~0u;
    g_loc_untimed = 0;
    pthread_mutex_unlock(&g_lock);
    pthread_once(&g_wake_once, wake_init);
    {
        struct sched_param sp;
        int policy = -1;
        pthread_getschedparam(pthread_self(), &policy, &sp);
        /* Every libcicplay thread is created with the default attributes, so it runs at this thread's priority:
         * CPL_SESSION_PRIO whichever of the plugin's threads called cicplay_start (the HMI thread has it). */
#ifdef __QNXNTO__
        if (sp.sched_priority != CPL_SESSION_PRIO) {
            int was = sp.sched_priority;
            sp.sched_priority = CPL_SESSION_PRIO;
            int rc = pthread_setschedparam(pthread_self(), SCHED_RR, &sp);
            pthread_getschedparam(pthread_self(), &policy, &sp);
            LOGI(TAG, "worker priority %d -> %d, rc %d", was, sp.sched_priority, rc);
        }
#endif
        LOGI(TAG, "worker priority %d (policy %d), inherited by the receive threads", sp.sched_priority,
             policy);
    }
    LOGI(TAG, "TCP ACK: once at the end of each USB transfer");

    if (!(mfi = cp_mfi_local_load(CPL_MFI_DIR))) {
        snprintf(g_result, sizeof(g_result), "%s", CPL_MSG_RESULT_MFI_MISSING);
        status(CPL_MSG_MFI_MISSING);
        goto out;
    }
    mkdir(CPL_STATE_DIR, 0700);
    g_route_on = 0;
    video_dsp_set_key_frame_request(on_key_frame_request, NULL);

    struct airplay_config ac;
    memset(&ac, 0, sizeof(ac));
    ac.name = car_name();
    ac.model = CPL_MODEL;
    ac.manufacturer = CPL_MANUFACTURER;
    ac.storage_dir = CPL_STATE_DIR;
    ac.width_px = CPL_WIDTH;
    ac.height_px = CPL_HEIGHT;
    ac.max_fps = CPL_FPS;
    {
        char word[16];
        FILE *f = fopen(CPL_DARK_TXT, "r");
        int n = f ? (int)fread(word, 1, sizeof(word), f) : 0;
        if (f)
            fclose(f);
        ac.automatic_look = dark_mode_of(word, n) != DARK_NEVER;
        if (!ac.automatic_look)
            g_night = -1;          /* what an earlier session was told is not for this one */
        LOGI(TAG, "dark mode: %s", ac.automatic_look ? "on" : "never");
    }
    {
        FILE *f = fopen(CPL_FPS_TXT, "r");
        int v = 0;
        if (f) {
            if (fscanf(f, "%d", &v) == 1 && v >= 5 && v <= 60)
                ac.max_fps = v;
            fclose(f);
        }
        LOGI(TAG, "maxFPS offered: %d%s", ac.max_fps, f ? " (" CPL_FPS_TXT ")" : "");
    }
    ac.media_output_latency_us = CPL_MEDIA_LATENCY_US;
    LOGI(TAG, "media outputLatencyMicros offered: %d", ac.media_output_latency_us);
    ac.view_areas[0].x = 0;
    ac.view_areas[0].y = 0;
    ac.view_areas[0].width = CPL_UI_WIDTH;
    ac.view_areas[0].height = CPL_HEIGHT;
    ac.view_area_count = 1;
    /* Native 1280x480 route, the only video route: the DSP writes YCbCr 4:2:2 into two surfaces of
     * our own on hardware layer L1 (rgb_route.c, l1_layer.c). It needs the mailbox page and Carmine's
     * BAR2; without them there is nothing to show the picture with, so this Connect ends here with a
     * status. */
    g_rgb_offered = 0;
    if (cpr_prepare() != 0) {
        LOGE(TAG, "rgb.prepare.failed: no mailbox or BAR2 (above): no picture is possible, Connect refused");
        snprintf(g_result, sizeof(g_result), "%s", CPL_MSG_RESULT_NO_DSP_ROUTE);
        status(CPL_MSG_NO_DSP_ROUTE);
        goto out;
    }
    g_rgb_offered = 1;
    cpr_set_stream_on(g_rgb_offered);
    /* The phone lays out for the 1280x480 panel. */
    ac.width_px = CPL_WIDE_WIDTH;
    ac.view_areas[0].width = CPL_WIDE_WIDTH;
    ac.width_mm = CPL_WIDE_MM_W;
    ac.height_mm = CPL_WIDE_MM_H;
    LOGI(TAG, "display offered %dx%d (native, L1), view area %dx%d, %dx%d mm", ac.width_px, ac.height_px,
         ac.view_areas[0].width, ac.view_areas[0].height, ac.width_mm, ac.height_mm);
    /* iDrive, no touchscreen: declare the display knob-only (no touch) so iOS uses knob-navigation UI
     * (declaring touch alongside knob causes directional pushes to pan maps instead of moving focus). */
    ac.knob_primary = true;
    LOGI(TAG, "display offered knob-only (features knobs, no touchscreen)");
    {
        FILE *f = fopen(CPL_DRIVE_TXT, "r");
        int v = 0;
        if (f) {
            if (fscanf(f, "%d", &v) != 1 || v < 0 || v > 1) {
                LOGW(TAG, CPL_DRIVE_TXT " ignored: want 0 (LHD) or 1 (RHD)");
                v = 0;
            }
            fclose(f);
        }
        ac.right_hand_drive = v == 1;
        LOGI(TAG, "drive side offered as %s%s", v ? "RHD" : "LHD", f ? " (" CPL_DRIVE_TXT ")" : "");
    }
    /* A hung USB (the cable's session ended that way) is put right by the wired open, never by the wireless one. Not when
     * the phone was unplugged since and the dongle took its place: then only io-usb's list still has the phone. Only what
     * the dongle's watch has seen (Auto-open): a new connection to an io-usb that is stuck may never be closed again. */
    if (cp_usb_qnx_dead() && cp_rtl_qnx_present())
        (void)cp_usb_qnx_forget_unplugged();
    wireless = !cp_usb_qnx_dead() && !cp_usb_qnx_apple_present() && cp_rtl_qnx_probe(400);
    pthread_mutex_lock(&g_lock);
    g_wireless_mode = wireless;
    g_bt_peer[0] = '\0';
    g_sta_here = g_sta_fresh = g_bt_waits_sta = 0;
    g_said_bt[0] = '\0';
    g_said_has_wifi = 0;
    pthread_mutex_unlock(&g_lock);
    g_bt_drop_req = 0;

    ac.microphone = true;     /* FACBMIC voice 2 (voice_qnx.c) */
    offer_codecs(&ac, wireless);
    ac.screen_idle_timeout_ms = wireless ? 10000 : 0;
    ac.video_length4 = true;  /* keep wire 4-byte NAL lengths straight into /cpl_live */
    ac.mfi = mfi;
    struct cpl_oem_icon_set oem_icons;
    if (cpl_oem_icon_load_dir(CPL_ICONS_DIR, CPL_OEM_LABEL, &oem_icons) > 0) {
        ac.oem_icon_label = oem_icons.label;
        ac.oem_icon_count = oem_icons.count;
        for (int i = 0; i < oem_icons.count && i < AIRPLAY_MAX_OEM_ICONS; i++) {
            ac.oem_icons[i].width_px = oem_icons.icons[i].width_px;
            ac.oem_icons[i].height_px = oem_icons.icons[i].height_px;
            ac.oem_icons[i].prerendered = oem_icons.icons[i].prerendered;
            ac.oem_icons[i].data = oem_icons.icons[i].data;
            ac.oem_icons[i].len = oem_icons.icons[i].len;
        }
    }
    static const struct airplay_callbacks acb = {
        .video_config = on_video_config,
        .video_frame = on_video_frame,
        .video_wanted = on_video_wanted,
        .audio_open = on_audio_open,
        .audio_packet = on_audio_packet,
        .audio_lost = on_audio_lost,
        .audio_wanted = on_audio_wanted,
        .audio_close = on_audio_close,
        .audio_flush = on_audio_flush,
        .mic_open = on_mic_open,
        .mic_close = on_mic_close,
        .iap_tunnel = on_iap_tunnel,
        .session_state = on_session_state,
        .command = on_command,
        .phone_call = on_phone_call,
        .teardown_all = on_teardown_all,
        .phone_ids = on_phone_ids,
    };
    /* Before the receiver: its callbacks may open voice streams at once. */
    voice_start();
    pthread_mutex_lock(&g_lock);
    g_request_ui = 0;
    pthread_mutex_unlock(&g_lock);
    g_call_mode = 0;
    g_telephony_open = 0;
    g_alert_open = 0;
    struct airplay_server *airplay = airplay_start(&ac, &acb, &s);
    cpl_oem_icon_free(&oem_icons);
    if (!airplay) {
        LOGE(TAG, "the AirPlay receiver did not start");
        snprintf(g_result, sizeof(g_result), "%s", CPL_MSG_RESULT_AIRPLAY);
        status(CPL_MSG_AIRPLAY_ERROR);
        end = CICPLAY_END_OPEN_FAILED;
        goto out;
    }
    pthread_mutex_lock(&g_lock);
    g_airplay = airplay;
    pthread_mutex_unlock(&g_lock);
    input_running = input_start(&input_tid) == 0;

    char serial[32] = "CIC-";
    for (const char *p = airplay_device_id(airplay); *p && strlen(serial) + 1 < sizeof(serial); p++)
        if (*p != ':')
            strncat(serial, p, 1);

    static const struct iap2_callbacks icb = {
        .on_stage = on_iap2_stage,
        .on_closed = on_iap2_closed,
        .on_message = cpl_meta_on_iap2_message,
        .on_location_wanted = on_location_wanted,
    };

    if (wireless) {
        struct rtl_usb *wlan_usb = NULL;
        struct bt_hci_usb *bt_usb = NULL;
        status(CPL_MSG_WL_STARTING);
        rtl_qnx = cp_rtl_qnx_open(mono_ms() + 15000, cicplay_stopping, &wlan_usb, &bt_usb);
        if (!rtl_qnx || !wlan_usb) {
            if (!cicplay_stopping()) {   /* as below: the open ends early on a stop */
                snprintf(g_result, sizeof(g_result), "%s", CPL_MSG_RESULT_WL_DONGLE);
                status(CPL_MSG_WL_USB_ERROR);
            }
            end = CICPLAY_END_OPEN_FAILED;
            goto stop;
        }
        if (!bt_usb) { /* the phone gets the Wi-Fi's name and password over Bluetooth: without it nothing connects */
            snprintf(g_result, sizeof(g_result), "%s", CPL_MSG_RESULT_WL_BT);
            status(CPL_MSG_WL_USB_ERROR);
            end = CICPLAY_END_OPEN_FAILED;
            goto stop;
        }
        struct cp_wireless_cfg wlcfg;
        memset(&wlcfg, 0, sizeof(wlcfg));
        wlcfg.name = car_name();
        wlcfg.fw_dir = CPL_FW_DIR;
        wlcfg.state_dir = CPL_STATE_DIR;
        wlcfg.channel = 36;
        wlcfg.bw_mhz = 40;
        wlcfg.airplay_port = airplay_port(airplay);
        wlcfg.device_id = airplay_device_id(airplay);
        wlcfg.public_key_hex = airplay_public_key_hex(airplay);
        wlcfg.source_version = airplay_source_version(airplay);
        wlcfg.pairing_id = airplay_pairing_id(airplay);
        wlcfg.features = airplay_features(airplay);
        wlcfg.on_rfcomm_ready = on_wl_rfcomm_ready;
        wlcfg.on_rfcomm_closed = on_wl_rfcomm_closed;
        wlcfg.on_sta_authorized = on_wl_sta_authorized;
        wlcfg.on_sta_disconnected = on_wl_sta_disconnected;
        wlcfg.airplay_came = on_wl_airplay_came;
        wlcfg.on_progress = on_wl_progress;
        wlcfg.on_ctrl_unpublished = on_wl_ctrl_unpublished;
        wlcfg.user = &s;
        wlcfg.cancelled = cicplay_stopping;
        /* The AirPlay screen mirroring receiver runs beside CarPlay in every wireless session. */
        struct cp_mdns_extra mirror_mdns[2];
        wlcfg.mdns_extra_count = mirror_start(&s, &ac, mirror_mdns);
        wlcfg.mdns_extra = mirror_mdns;
        wireless_ctx = cp_wireless_start(wlan_usb, bt_usb, &wlcfg);
        if (!wireless_ctx) {
            if (!cicplay_stopping()) {   /* a stop is no failure: no error text, the end says "stopped" */
                snprintf(g_result, sizeof(g_result), CPL_MSG_RESULT_WL_FAILED,
                         cp_wireless_failed_step());
                status(CPL_MSG_WL_START_ERROR);
            }
            end = CICPLAY_END_OPEN_FAILED;
            goto stop;
        }
        pthread_mutex_lock(&g_lock);
        g_wireless = wireless_ctx;
        pthread_mutex_unlock(&g_lock);
        cp_wireless_clear_manual_disconnect(wireless_ctx);
        cp_wireless_page_phone(wireless_ctx, 1);
        status(CPL_MSG_WL_WAITING);
    } else {
        status(cp_usb_qnx_dead() ? CPL_MSG_USB_RESTARTING : CPL_MSG_CONNECT_USB);
        cp_usb_qnx_on_restart(on_usb_restart);
        int urc = usb_iphone_open(NULL, CPL_STATE_DIR, 30000, &usb);
        if (urc < 0) {
            int denied = urc == USB_IPHONE_ERR_DENIED;
            snprintf(g_result, sizeof(g_result), "%s",
                     denied ? CPL_MSG_RESULT_PAIRING_DENIED : CPL_MSG_RESULT_NO_IPHONE);
            status(denied ? CPL_MSG_PAIRING_DENIED : CPL_MSG_NO_IPHONE);
            end = CICPLAY_END_LINK;
            goto stop;
        }
        usb_open = 1;
        status(CPL_MSG_STATE_WAITING);

        struct iap2_wired_config wc;
        memset(&wc, 0, sizeof(wc));
        wc.name = car_name();
        wc.model = CPL_MODEL;
        wc.manufacturer = CPL_MANUFACTURER;
        wc.serial = serial;
        wc.firmware_version = CPL_VERSION;
        wc.hardware_version = "1.0";
        wc.usb_interface = 3;
        wc.available_current_ma = CPL_CHARGE_MA;
        wc.ip_addresses[0] = usb.address;
        wc.ip_address_count = 1;
        wc.airplay_port = airplay_port(airplay);
        wc.device_id = airplay_device_id(airplay);
        wc.public_key_hex = airplay_public_key_hex(airplay);
        wc.source_version = airplay_source_version(airplay);
        wc.location = 1;
        iap2 = iap2_wired_start(usb.carkit, &wc, mfi, &icb, &s);
        if (!iap2) {
            LOGE(TAG, "iAP2 (wired) did not start");
            snprintf(g_result, sizeof(g_result), "%s", CPL_MSG_RESULT_IAP2);
            status(CPL_MSG_IAP2_ERROR);
            end = CICPLAY_END_LINK;
            goto stop;
        }
        pthread_mutex_lock(&g_lock);
        g_iap2 = iap2;
        pthread_mutex_unlock(&g_lock);
    }

    struct timespec last_idr = {0, 0};
    char phone[18] = "";
    int phone_used = 0;
    struct gps_tick gps;
    memset(&gps, 0, sizeof(gps));
    struct recall_state recall;
    memset(&recall, 0, sizeof(recall));
    int night_was = -1;
    int voice_was = 0, conn_was = 0, prompt_was = 0, pconn_was = 0, il_was_active = 0;
    struct cpu_mark cpu_a;
    cpu_read(&cpu_a);
    while (!g_stop && !g_closed) {
        struct timespec now;
        int steady = g_state == AIRPLAY_STATE_ACTIVE && !g_start_sent_ms && !g_screen_back_was &&
                     !g_hidden_since_ms && !g_want_key_frame && !g_want_catch_up;
        worker_wait(steady ? 500 : 200);
        /* The dongle's RX has ended: nothing comes from the phone any more, and with screen mirroring no timeout would
           end the session. It ends now, also while waiting for the phone. */
        if (wireless && wireless_ctx && cp_wireless_dongle_gone(wireless_ctx)) {
            int unplugged = cp_rtl_qnx_gone();
            LOGE(TAG, "[cicplay.wl.gone] the Wi-Fi dongle %s: the session ends now",
                 unplugged ? "was unplugged" : "stopped answering (its USB failed)");
            const char *why = unplugged ? CPL_MSG_RESULT_WL_UNPLUGGED : CPL_MSG_RESULT_WL_DONGLE;
            pthread_mutex_lock(&g_lock);
            snprintf(g_result, sizeof(g_result), "%s", why);
            pthread_mutex_unlock(&g_lock);
            status(why);
            g_dongle_lost = unplugged;
            end = unplugged ? CICPLAY_END_DONGLE_UNPLUGGED : CICPLAY_END_DONGLE_FAILED;
            break;
        }
        if (wireless && wireless_ctx) {
            struct cp_stream *bt_stream = NULL;
            pthread_mutex_lock(&g_lock);
            bt_stream = g_pending_bt_stream;
            g_pending_bt_stream = NULL;
            pthread_mutex_unlock(&g_lock);
            if (bt_stream) {
                pthread_mutex_lock(&g_lock);
                struct iap2_client *old_iap2 = g_iap2;
                g_iap2 = NULL;
                pthread_mutex_unlock(&g_lock);
                if (old_iap2)
                    iap2_client_stop(old_iap2);

                /* A phone that just paired gets a Wi-Fi password no phone had before. */
                (void)cp_wireless_rotate_if_paired(wireless_ctx);
                struct iap2_wireless_config wic;
                memset(&wic, 0, sizeof(wic));
                wic.name = car_name();
                wic.model = CPL_MODEL;
                wic.manufacturer = CPL_MANUFACTURER;
                wic.serial = serial;
                wic.firmware_version = CPL_VERSION;
                wic.hardware_version = "1.0";
                wic.bluetooth_mac = cp_wireless_bt_mac(wireless_ctx);
                wic.ssid = cp_wireless_ssid(wireless_ctx);
                wic.passphrase = cp_wireless_passphrase(wireless_ctx);
                wic.channel = cp_wireless_channel(wireless_ctx);
                wic.security = IAP2_WIFI_WPA_WPA2;
                wic.bssid = cp_wireless_bssid(wireless_ctx);
                wic.ip_addresses[0] = cp_wireless_ipv4(wireless_ctx);
                wic.ip_address_count = 1;
                if (cp_wireless_ipv6(wireless_ctx)[0])
                    wic.ip_addresses[wic.ip_address_count++] = cp_wireless_ipv6(wireless_ctx);
                wic.airplay_port = airplay_port(airplay);
                wic.device_id = airplay_device_id(airplay);
                wic.public_key_hex = airplay_public_key_hex(airplay);
                wic.source_version = airplay_source_version(airplay);
                wic.location = 1;
                iap2 = iap2_wireless_start(bt_stream, &wic, mfi, &icb, &s);
                if (!iap2) {
                    LOGE(TAG, "iap2_wireless_start failed");
                    bt_stream->close(bt_stream);
                } else {
                    pthread_mutex_lock(&g_lock);
                    g_iap2 = iap2;
                    pthread_mutex_unlock(&g_lock);
                }
            }
            if (g_bt_drop_req) {
                g_bt_drop_req = 0;
                pthread_mutex_lock(&g_lock);
                struct iap2_client *cur = g_iap2;
                pthread_mutex_unlock(&g_lock);
                if (cur)
                    iap2_close_bluetooth(cur);
                cp_wireless_drop_bt(wireless_ctx);
            }
            phones_tick(wireless_ctx, phone, &phone_used);
            recall_tick(wireless_ctx, phone, &recall);
        }
        media_apply(&s);
        gps_tick(&gps, mono_ms());
        hidden_screen_tick(airplay, mono_ms());
        if (g_mirror && g_start_sent_ms && g_state == AIRPLAY_STATE_LISTENING &&
            mono_ms() - g_start_sent_ms > AIRPLAY_CONNECT_MS) {
            LOGI(TAG, "no CarPlay for %d s: the session stays for screen mirroring",
                 AIRPLAY_CONNECT_MS / 1000);
            g_start_sent_ms = 0;
        }
        if (g_start_sent_ms && g_state == AIRPLAY_STATE_LISTENING &&
            mono_ms() - g_start_sent_ms > AIRPLAY_CONNECT_MS) {
            int came = g_phone_came;
            LOGE(TAG, "the iPhone did not connect to AirPlay within %d s of %s",
                 AIRPLAY_CONNECT_MS / 1000,
                 came ? "leaving it (no CarPlay start sent again)" : "the CarPlay start");
            pthread_mutex_lock(&g_lock);
            snprintf(g_result, sizeof(g_result), "%s",
                     came ? CPL_MSG_RESULT_LEFT_AIRPLAY
                     : wireless ? CPL_MSG_RESULT_NO_AIRPLAY_WL
                                : CPL_MSG_RESULT_NO_AIRPLAY_USB);
            pthread_mutex_unlock(&g_lock);
            status(CPL_MSG_IPHONE_NO_CONNECT);
            end = CICPLAY_END_NO_AIRPLAY;
            break;
        }
        int night_now = g_night;
        if (night_now >= 0 && night_now != night_was) {
            night_was = night_now;
            LOGI(TAG, "night mode %d: %s", night_now,
                 airplay_set_night_mode(airplay, night_now != 0) == 0 ? "sent" : "kept for the session's start");
        }
        int voice_now = voice_busy(), conn_now = g_voice_conn;
        if (voice_now != voice_was) {
            voice_was = voice_now;
            LOGI(TAG, "voice wanted=%d (CPPlugin %s connection 0x31)", voice_now,
                 voice_now ? "requests" : "releases, after its hold,");
        }
        if (conn_now != conn_was) {
            conn_was = conn_now;
            LOGI(TAG, "connection 0x31 %s (cicplay_voice_connection)",
                 conn_now ? "granted" : "released");
        }
        int prompt_now = voice_nav_busy(), pconn_now = g_prompt_conn;
        if (prompt_now != prompt_was) {
            prompt_was = prompt_now;
            LOGI(TAG, "prompt wanted=%d (CPPlugin %s connection 0x58)", prompt_now,
                 prompt_now ? "requests" : "releases, after its hold,");
        }
        if (pconn_now != pconn_was) {
            pconn_was = pconn_now;
            LOGI(TAG, "connection 0x58 %s (cicplay_prompt_connection)", pconn_now ? "granted" : "released");
        }
        clock_gettime(CLOCK_MONOTONIC, &now);
        long since = (now.tv_sec - last_idr.tv_sec) * 1000L + (now.tv_nsec - last_idr.tv_nsec) / 1000000L;
        if (key_frame_serve(&s, airplay, since))
            last_idr = now;
        screen_back_watch(airplay);
        if (g_state == AIRPLAY_STATE_ACTIVE) {
            struct cpu_mark cpu_b;
            cpu_read(&cpu_b);
            if (cpu_b.at_ns - cpu_a.at_ns >= CPU_WINDOW_MS * 1000000LL) {
                cpu_log(&cpu_a, &cpu_b);
                cpu_a = cpu_b;
            }
            il_tick(il_now_us());          /* the knob-latency line (input_latency.h) */
            il_was_active = 1;
        } else {
            cpu_read(&cpu_a);
            if (il_was_active)
                il_end(il_now_us());
            il_was_active = 0;
        }
    }

stop:
    ndr_gps_close();
    if (input_running)
        input_stop(input_tid);
    il_end(il_now_us());
    if (wireless) {
        struct cp_stream *pending_bt = NULL;
        mirror_stop();
        pthread_mutex_lock(&g_lock);
        g_airplay = NULL;
        pthread_mutex_unlock(&g_lock);
        airplay_stop(airplay);

        pthread_mutex_lock(&g_lock);
        iap2 = g_iap2;
        g_iap2 = NULL;
        pending_bt = g_pending_bt_stream;
        g_pending_bt_stream = NULL;
        g_location_wanted = 0;
        g_loc_logged_flags = ~0u;
        pthread_mutex_unlock(&g_lock);
        if (iap2)
            iap2_client_stop(iap2);
        if (pending_bt)
            pending_bt->close(pending_bt);

        pthread_mutex_lock(&g_lock);
        g_wireless = NULL;
        g_wireless_mode = 0;
        g_bt_peer[0] = '\0';
        pthread_mutex_unlock(&g_lock);
        if (wireless_ctx)
            cp_wireless_stop(wireless_ctx);
        if (rtl_qnx)
            cp_rtl_qnx_close(rtl_qnx);
    } else {
        pthread_mutex_lock(&g_lock);
        iap2 = g_iap2;
        g_iap2 = NULL;
        g_airplay = NULL;
        g_location_wanted = 0;
        g_loc_logged_flags = ~0u;
        pthread_mutex_unlock(&g_lock);
        if (iap2)
            iap2_client_stop(iap2);
        if (usb_open)
            usb_iphone_close(&usb);
        airplay_stop(airplay);
    }
out:
    /* After airplay_stop: no callback can reach the voice streams any more. */
    voice_stop();
    g_voice_conn = 0;
    g_prompt_conn = 0;
    g_call_mode = 0;
    g_telephony_open = 0;
    g_alert_open = 0;
    video_dsp_set_key_frame_request(NULL, NULL);
    if (g_screen_back_was) {       /* airplay_stop ended the asking: the route waits for no screen of this session */
        g_screen_back_was = 0;
        cicplay_rgb_screen_wait(0, 0);
    }
    /* The mailbox stays (never freed); no SEI for anything after this session. The plugin
     * writes enable 0 at its display stop (cicplay_rgb_stop). */
    cpr_set_stream_on(0);
    g_rgb_offered = 0;
    media_close(&s);
    g_route_on = 0;
    if (mfi)
        cp_mfi_local_free(mfi);
    g_video_ready = 0;
    g_video_need_idr = 0;
    g_mirror_session = 0;
    hidden_screen_reset();
    g_state = AIRPLAY_STATE_LISTENING;
    if (!g_result[0])
        snprintf(g_result, sizeof(g_result), "%s", g_stop ? CPL_MSG_RESULT_STOPPED : CPL_MSG_RESULT_ENDED);
    LOGI(TAG, "RESULT %s", g_result);
    g_last_end = (wireless ? CICPLAY_END_WIRELESS : 0) |
                 (g_stop ? CICPLAY_END_STOPPED : end ? end : g_closed ? CICPLAY_END_LINK : CICPLAY_END_OTHER);
    status(CPL_MSG_SESSION_ENDED);
    g_busy = 0;
    return NULL;
}

/* ---------------- exported API (CPPlugin, dlsym) ---------------- */
int cicplay_start(void)
{
    pthread_attr_t a;
    pthread_t t;
    int busy;
    pthread_mutex_lock(&g_lock);         /* called from the HMI thread and from the plugin's auto-open thread */
    busy = g_busy;
    g_busy = 1;
    pthread_mutex_unlock(&g_lock);
    if (busy)
        return 1;
    g_stop = 0;
    g_closed = 0;
    g_recall_off = 0;
    g_recall_now = 0;
    g_recall_unpublished = 0;
    g_screen_visible = 1;
    g_result[0] = 0;
    snprintf(g_status, sizeof(g_status), "starting...");
    pthread_attr_init(&a);
    pthread_attr_setdetachstate(&a, PTHREAD_CREATE_DETACHED);
    pthread_attr_setstacksize(&a, 512 * 1024);
    if (pthread_create(&t, &a, worker, NULL) != 0) {
        g_busy = 0;
        snprintf(g_status, sizeof(g_status), "error creating thread");
        return -1;
    }
    return 0;
}

int cicplay_busy(void) { return g_busy; }

/* Non-zero once Disconnect (CICPLAY_IN_BYEBYE) asked the session to stop: the
 * cancel hook for the USB and pairing waits (usb_iphone_qnx.c). */
int cicplay_stopping(void) { return g_stop; }
void cicplay_set_status(const char *s) { status(s); }

/* The returned text may change under the caller; CPPlugin copies it at once. */
const char *cicplay_status(void) { return g_status; }
const char *cicplay_result(void) { return g_result; }

/* 1 once the phone's screen stream is running and its codec configuration has
 * arrived: the point where CPPlugin starts the CIC's video route. */
int cicplay_video_ready(void)
{
    return (g_state == AIRPLAY_STATE_ACTIVE && g_video_ready) || (g_mirror_live && g_mirror_ready);
}

/* CPPlugin (HMI thread): on = 1 once its route checks passed and audio C4 was
 * requested, 0 when it gives the route back. Returns at once; the worker opens
 * or closes the media backends within 200 ms. */
int cicplay_video_route(int on)
{
    g_route_req = on != 0;
    wake_worker();
    return 0;
}

/* CPPlugin (HMI thread): 1 while CarPlay's picture is (or is wanted) on screen,
 * 0 while hidden (background audio, another source, CIC pages over CarPlay).
 * Returns at once; the worker pauses and resumes the phone's screen stream. */
void cicplay_screen_visible(int visible)
{
    int v = visible != 0;
    if (v == g_screen_visible)
        return;
    g_screen_visible = v;
    if (!v)
        g_video_need_idr = 1;
    wake_worker();
}

/* CPPlugin (HMI thread, display start): 1 if this session offered the phone 1280x480 for the
 * native route (mailbox and BAR2 ready). The display start then calls cicplay_rgb_start (rgb_route.c);
 * when that fails the display stops with a status. */
int cicplay_rgb_offered(void) { return g_rgb_offered; }

/* CPPlugin (HMI thread, polled): 1 while the phone has the microphone open or
 * voice audio (Siri, a call, an alert; not a prompt) is queued or playing. The
 * plugin requests audio connection 0x31 while it is 1 and releases it (then
 * requests C4 again) some seconds after it went to 0. Lock-free. */
int cicplay_voice_wanted(void) { return voice_busy(); }

/* CPPlugin (HMI thread, steering-wheel telephone button): CPL_CALL_ACTIVE while
 * stream 100 "telephony" is open, CPL_CALL_RINGING while modesChanged reports
 * phoneCall=true or stream 100 "alert" is open, else CPL_CALL_IDLE. Lock-free. */
int cicplay_call_state(void)
{
    if (g_telephony_open)
        return CPL_CALL_ACTIVE;
    if (g_call_mode || g_alert_open)
        return CPL_CALL_RINGING;
    return CPL_CALL_IDLE;
}

/* CPPlugin (HMI thread): 1 once 0x31 is granted, 0 right before it is
 * released. FABSDS is written and FACBMIC's audio sent only while 1; on 0
 * the playback stops at once (what is still queued stays queued). Returns at
 * once. */
void cicplay_voice_connection(int on)
{
    voice_connection(on);          /* the worker logs the change (no file I/O here) */
    g_voice_conn = on != 0;
}

/* CPPlugin (HMI thread): HSCT snapshot for 0x2e (MOST mic) and BMW phone connections during 0x31 (log only). */
void cicplay_voice_hsct(int mic_listed, int mic_state, int phone_bt)
{
    voice_hsct_mic(mic_listed, mic_state, phone_bt);
}

/* CPPlugin (HMI thread, polled): 1 while a prompt (stream 101) is queued or playing on FABNavi. The plugin requests
 * audio connection 0x58 (BMW's navigation voice: the car mixes it over the music) while it is 1 and releases it
 * a while after it went to 0. Lock-free. */
int cicplay_prompt_wanted(void) { return voice_nav_busy(); }

/* CPPlugin (HMI thread): 1 once 0x58 is granted, 0 right before it is released. FABNavi is written only while 1.
 * Returns at once. */
void cicplay_prompt_connection(int on)
{
    voice_nav_connection(on);      /* the worker logs the change (no file I/O here) */
    g_prompt_conn = on != 0;
}

/* CPPlugin (poll thread, at Connect, before auxsrc and cicaalive): opens the DRA300's decoder 3 and closes it again,
 * nothing played. 0: it works; < 0: it does not (logged; cicplay_audio_state says FAILED until an open works). There
 * is no other sound path: the session goes on, the picture without sound. Blocks for up to a few seconds when the
 * DSP does not answer. */
int cicplay_dra300_probe(void)
{
    struct dra_out_cfg c;
    dra_out_cfg_default(&c);
    return dra_out_probe(&c) == 0 ? 0 : -1;
}

/* CPPlugin (any thread, polled): CPL_AUDIO_* (cpl_paths.h). CPL_AUDIO_DRA300_FAILED: the probe failed or decoder 3
 * failed 3 times in a row: CPPlugin shows it on the page (no other sound path). */
int cicplay_audio_state(void) { return dra_out_state(); }

/* CPPlugin (HMI thread, polled): 1 if the phone sent requestUI (OEM exit icon selected)
 * since the last call, clearing the pending flag; 0 otherwise. */
int cicplay_take_request_ui(void)
{
    int pending;
    pthread_mutex_lock(&g_lock);
    pending = g_request_ui;
    g_request_ui = 0;
    pthread_mutex_unlock(&g_lock);
    return pending;
}

/* Plugin thread (HMI). Queues the input and returns at once: 0 queued, -1
 * dropped (no session, or the queue is full; a tilt release is never dropped
 * for a full queue). */
int cicplay_input(int kind, int a, int b)
{
    int rc = -1;
    if (kind == CICPLAY_IN_BYEBYE) {
        g_stop = 1;
        wake_worker();
        return 0;
    }
    if (kind == CICPLAY_IN_RECALL) {
        if (!g_busy || a < CPL_RECALL_HOLD || a > CPL_RECALL_NOW)
            return -1;
        if (a == CPL_RECALL_NOW) {
            g_recall_off = 0;
            g_recall_now = 1;
        } else {
            g_recall_off = a == CPL_RECALL_HOLD;
        }
        wake_worker();
        return 0;
    }
    if (kind == CICPLAY_IN_LOCATION) {
        struct cpl_location loc;
        memset(&loc, 0, sizeof(loc));
        loc.lat = a;
        loc.lon = b;
        return location_queue(&loc, 1);
    }
    if (kind != CICPLAY_IN_KNOB && kind != CICPLAY_IN_TILT && kind != CICPLAY_IN_BUTTON &&
        kind != CICPLAY_IN_REQUEST_UI)
        return -1;
    if (kind == CICPLAY_IN_REQUEST_UI && !request_ui_url(a))
        return -1;
    pthread_mutex_lock(&g_inq_lock);
    if (g_inq_run && g_inq_head - g_inq_tail < INPUT_QUEUE) {
        struct input_event *e = &g_inq[g_inq_head % INPUT_QUEUE];
        memset(e, 0, sizeof(*e));
        e->kind = kind;
        e->a = a;
        e->b = b;
        e->at_us = il_now_us();
        g_inq_head++;
        pthread_cond_signal(&g_inq_cond);
        rc = 0;
    } else if (g_inq_run && kind == CICPLAY_IN_TILT && !a && !b) {
        g_inq_rest = 1;
        g_inq_rest_at = g_inq_head;
        rc = 0;
    }
    pthread_mutex_unlock(&g_inq_lock);
    if (rc != 0 && kind == CICPLAY_IN_TILT)
        LOGW(TAG, "tilt a=%d b=%d dropped: no session or queue full", a, b);
    return rc;
}

/* Plugin thread (HMI). Queues an extended GPS fix (lat/lon + optional
 * altitude, speed, course, HDOP, UTC) and returns at once: 0 queued, -1
 * dropped (NULL, no session, or queue full). */
int cicplay_location(const struct cpl_location *loc)
{
    return location_queue(loc, 1);
}

/* ---------------- USB watch, for auto-open (CPPlugin) ---------------- */
static volatile unsigned g_arrivals = 0;
static void on_apple_arrived(void *user)
{
    (void)user;
    g_arrivals++;
}

static volatile int g_rtl_watch;         /* the dongle's watch is wanted */

/* io-usb is restarted (usb_qnx.c, a wired Connect after USB hung), or a connection to it failed and is tried again: the
 * dongle's watch has its own. */
static void on_usb_restart(int up)
{
    if (!g_rtl_watch)
        return;
    if (!up)
        cp_rtl_qnx_watch_stop();
    else if (cp_rtl_qnx_watch_start(on_apple_arrived, NULL) != 0)
        LOGW(TAG, "no watch for the wireless dongle after the new connection to io-usb");
}

/* Starts watching io-usb for an Apple phone or RTL8821CU wireless dongle.
 * 0, or -1 if io-usb cannot be reached. */
int cicplay_watch_start(void)
{
    log_setup();
    int rc_apple = cp_usb_qnx_watch_start(on_apple_arrived, NULL);
    int rc_rtl = cp_rtl_qnx_watch_start(on_apple_arrived, NULL);
    g_rtl_watch = rc_rtl == 0;
    int rc = (rc_apple == 0 || rc_rtl == 0) ? 0 : -1;
    LOGI(TAG, "USB watch %s (apple=%d rtl=%d)", rc == 0 ? "started" : "failed", rc_apple, rc_rtl);
    return rc;
}
void cicplay_watch_stop(void)
{
    cp_usb_qnx_watch_stop();
    g_rtl_watch = 0;
    cp_rtl_qnx_watch_stop();
}
/* Counts attaches of an Apple phone or RTL8821CU dongle since the watch started: CPPlugin polls it. */
int cicplay_arrivals(void) { return (int)g_arrivals; }
/* 1 if an Apple phone or RTL8821CU wireless dongle is attached now. A dongle still in its CD-ROM mode does not count:
 * its eject is under way (usb_rtl8821cu_qnx.c), and Auto-open starts when it comes back as the Wi-Fi device, an arrival
 * of its own. Started before, the session would fail, and two such failures in a row pause Auto-open. */
int cicplay_apple_present(void) { return cp_usb_qnx_apple_present() || cp_rtl_qnx_ready(); }
/* 1 if an Apple phone is attached by cable now (the dongle not counted): a Connect now goes wired. */
int cicplay_wired_present(void) { return cp_usb_qnx_apple_present(); }
/* 1 if USB hung in the last session: the next Connect restarts io-usb first. CPPlugin then connects again by itself. */
int cicplay_usb_hung(void) { return cp_usb_qnx_dead(); }
/* After such an end, 1 once when the phone was unplugged and plugged in again without io-usb reporting either: CPPlugin
 * then connects (the open switches the port off and on). Polled about once a second while no session runs. */
int cicplay_usb_replug_unseen(void) { return cp_usb_qnx_replug_unseen(); }
/* 1 if the last session ended because its Wi-Fi dongle was unplugged: CPPlugin connects again when it is back. */
int cicplay_dongle_lost(void) { return g_dongle_lost; }
/* How the last session ended: CICPLAY_END_* | CICPLAY_END_WIRELESS (cpl_paths.h). CICPLAY_END_NONE while one runs and
 * before the first. */
int cicplay_last_end(void) { return g_last_end; }
