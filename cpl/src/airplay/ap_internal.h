/* Shared declarations between the AirPlay receiver's source files. */
#ifndef AP_INTERNAL_H
#define AP_INTERNAL_H

#include <pthread.h>
#include <stdio.h>

#include "airplay.h"
#include "ap_bplist.h"
#include "ap_crypto.h"
#include "ap_net.h"
#include "ap_rtsp.h"
#include "cp_atomic.h"
#include "cp_log.h"

#define AP_MAX_SESSIONS 4
#define AP_MAX_AUDIO 4
#define AP_MAX_PAIRINGS 16
/* How often blocked receive loops look at their stop flag. */
#define AP_POLL_MS 200

#define AP_MAIN_UUID "b7e6c5a0-1111-4000-8000-000000000001"
#define AP_ALT_UUID "b7e6c5a0-2222-4000-8000-000000000002"
#define AP_IAP_DATASTREAM_UUID "E9459FD0-BCAD-4C45-820F-1E72447EF2F2"

#define AP_HID_TOUCH 707406378
#define AP_HID_KNOB 707406379
#define AP_HID_MEDIA 707406380
#define AP_HID_TELEPHONY 707406381

#define AP_STREAM_BUFFERED_AUDIO AIRPLAY_STREAM_MAIN_BUFFERED_AUDIO
#define AP_STREAM_DATA 130

/* Main Screen's holder as the phone last said it in modesChanged (its "entity" for resourceID 1). UNKNOWN from
 * our Take until the phone answers it: a stream it sets up in that time is not yet taken as the phone's own. */
#define AP_SCREEN_OWNER_UNKNOWN 0
#define AP_SCREEN_OWNER_PHONE 1     /* entity 1: the controller (the iPhone) */
#define AP_SCREEN_OWNER_ACCESSORY 2 /* entity 2: the accessory (us) */

struct ap_session;
struct ap_ntp;
struct ap_screen;
struct ap_audio;
struct ap_buffered;
struct ap_iap;

struct ap_pairing {
    char id[64];
    uint8_t public_key[32];
};

/* Pair-setup's first half (SRP's salt, verifier, b and B), computed before a phone asks for it. */
struct ap_srp_ahead {
    pthread_mutex_t lock;
    pthread_cond_t cond;
    pthread_t thread;
    bool started; /* thread to be joined */
    bool busy;    /* it is computing */
    struct ap_srp *srp;
};

struct airplay_server {
    struct airplay_config cfg; /* strings are owned copies */
    struct airplay_callbacks cb;
    void *user;

    /* Long-term identity (AirPlayIdentity). */
    uint8_t seed[32], public_key[32];
    char public_key_hex[65];
    char pairing_id[40];
    char device_id[18];
    char bt_address[18];

    struct ap_srp_ahead srp_ahead;

    pthread_mutex_t pair_lock;
    struct ap_pairing pairings[AP_MAX_PAIRINGS];
    int npairings;

    int listen_fd, port;
    pthread_t accept_thread;
    atomic_bool stopping;

    /* Guards the session table, the active session and the input state below.
     * Held while an input report is written so a session cannot vanish under
     * the caller. */
    pthread_mutex_t lock;
    struct ap_session *sessions[AP_MAX_SESSIONS];
    struct ap_session *active;
    int next_session_id;

    struct {
        bool down;
        int x, y;
    } touch[2];
    bool knob_select, knob_home, knob_back;
    /* The held tilt, and the id of the session whose phone was told (0 = none):
     * a later session on this server starts at rest. */
    int tilt_x, tilt_y, tilt_session;
    atomic_int night_mode; /* -1 unknown, else the last requested value */

    /* Main screen streams set up so far, by any session (counted in SETUP; only
     * a changed value matters). */
    atomic_int screen_setups;
    /* airplay_screen_back's thread. back_lock (initialised in airplay_start) guards back_thread and back_started;
     * back_cancel asks a running one to stop. */
    pthread_mutex_t back_lock;
    pthread_t back_thread;
    bool back_started;
    atomic_bool back_cancel;
    atomic_bool back_running; /* from airplay_screen_back until its thread ends (back, failed or stopped) */
    int back_wait_ms; /* tests: every attempt's wait for SETUP 110 (0: the attempt's own) */
    int back_delay_ms; /* tests: the wait before the first attempt (0: BACK_DELAY_MS) */
    int back_close_ms; /* tests: wait for an in-flight TEARDOWN when screen_open && screen_taken (0: default) */
    int back_start_delay_ms; /* delay requested by the current screen-back run */
    bool back_direct_first;  /* attempt 1 is direct Untake + requestUI (no pre-Take) */
    bool back_wait_close;    /* wait briefly for in-flight TEARDOWN before Untake */
};

/* Pair-setup state (PairSetup). */
struct ap_pair_setup {
    struct ap_srp *srp;
    uint8_t session_key[64];
    bool have_key;
};

/* Pair-verify state (PairVerify). */
struct ap_pair_verify {
    uint8_t public_key[32], peer_public_key[32], encrypt_key[32], shared[32];
    bool started, verified;
    char controller_id[64];
};

struct ap_session {
    struct airplay_server *server;
    int id;
    int fd;
    struct ap_addr peer;
    pthread_t thread;
    atomic_bool closed; /* asked to stop */
    atomic_bool done;   /* control thread finished; safe to join and free */

    struct ap_pair_setup pair_setup;
    struct ap_pair_verify pair_verify;
    struct ap_cipher cipher;
    bool encrypted;

    /* Event connection: the phone connects to event_port, then we are the
     * RTSP client on it. ev_lock guards ev_fd, ev_cipher writes and ev_cseq. */
    int ev_listen_fd, ev_port;
    pthread_t ev_thread;
    bool ev_thread_started;
    pthread_mutex_t ev_lock;
    int ev_fd;
    struct ap_cipher ev_cipher;
    unsigned ev_cseq;

    struct ap_ntp *ntp;
    int timing_port;
    int keepalive_fd, keepalive_port;
    pthread_t keepalive_thread;
    bool keepalive_started;

    struct ap_screen *screen;
    struct ap_screen *alt_screen; /* instrument cluster */
    atomic_bool screen_open;      /* main screen stream currently open */
    atomic_bool screen_taken;     /* accessory took Main Screen via changeModes */
    atomic_bool screen_asked;     /* our last changeModes for Main Screen was a Take */
    atomic_int screen_owner;      /* AP_SCREEN_OWNER_*: Main Screen's holder in the phone's last modesChanged */
    struct ap_audio *audio[AP_MAX_AUDIO];
    struct ap_buffered *buffered; /* stream 103; control thread only */
    bool main_buffered;           /* "mainBuffered" enabled in the session SETUP */
    struct ap_iap *iap;
    bool iap_pending; /* tunnel set up, callback not yet made */
    bool record_seen;
};

/* ---- ap_identity.c ---- */
int ap_identity_load(struct airplay_server *server);
void ap_pairing_save(struct airplay_server *server, const char *id, const uint8_t key[32]);
bool ap_pairing_find(struct airplay_server *server, const char *id, uint8_t key[32]);

/* ---- ap_pairing.c: each writes the response body into out ---- */
void ap_pair_setup_handle(struct ap_session *s, const uint8_t *body, size_t len, struct ap_buf *out);
void ap_pair_verify_handle(struct ap_session *s, const uint8_t *body, size_t len,
                           struct ap_buf *out);
/* Returns -1 for a malformed request (400). */
int ap_auth_setup_handle(struct cp_mfi *mfi, const uint8_t *body, size_t len, struct ap_buf *out);
void ap_pair_setup_reset(struct ap_pair_setup *ps);
/* The SRP state for the next pair-setup, computed in the background. init and free bracket the rest; prepare starts
 * the computation if there is none yet, and returns at once. Each state is handed out once. */
void ap_srp_ahead_init(struct airplay_server *server);
void ap_srp_ahead_prepare(struct airplay_server *server);
void ap_srp_ahead_free(struct airplay_server *server);

/* ---- ap_info.c ---- */
uint64_t ap_info_features(const struct airplay_config *cfg);
struct ap_pl *ap_info_build(const struct airplay_server *server);
void ap_hid_touch_report(uint8_t report[12], const struct airplay_server *server);
/* The knob's HID report descriptor (Apple's HIDKnobCreateDescriptor, byte for byte). Its 4-byte report: buttons
 * (select 1, home 2, back 4), X, Y, wheel. */
const uint8_t *ap_knob_descriptor(size_t *len);
/* Parses the audioFormat bit into fmt (AudioStreamCodec.fromFormatBits). */
void ap_audio_format_from_bits(uint64_t bits, struct airplay_audio_format *fmt);

/* ---- ap_session.c ---- */
struct ap_session *ap_session_start(struct airplay_server *server, int id, int fd,
                                    const struct ap_addr *peer);
/* Asks the session to end. Safe from any thread, including its own children. */
void ap_session_kill(struct ap_session *s, const char *reason);
/* Joins the control thread and frees. Only after done is set or kill was called. */
void ap_session_join(struct ap_session *s);
/* Sends "POST /command" on the event connection. Takes ownership of command.
 * Returns 0, -1 on a write failure (the session is killed), or -2 if the event
 * connection is not up yet. */
int ap_session_command(struct ap_session *s, struct ap_pl *command);
int ap_session_hid_report(struct ap_session *s, int uid, const uint8_t *report, size_t len);
/* Derives a 32-byte stream key: HKDF(shared, "DataStream-Salt" + id, label). */
int ap_session_stream_key(struct ap_session *s, uint64_t id, const char *label, uint8_t key[32]);
void ap_server_state(struct airplay_server *server, enum airplay_state state);

/* ---- ap_ntp.c ---- */
struct ap_ntp *ap_ntp_open(const char *bind_address, int *port);
void ap_ntp_start(struct ap_ntp *ntp, const struct ap_addr *peer, int peer_port);
/* Synchronised time as a 64-bit NTP timestamp (seconds since 1900 << 32). */
uint64_t ap_ntp_now(struct ap_ntp *ntp);
/* The same time in nanoseconds since 1900 (the scale ap_screen_sender_ns
 * returns); *synced is 0 until the first exchange with the phone. */
int64_t ap_ntp_now_ns(struct ap_ntp *ntp, int *synced);
void ap_ntp_close(struct ap_ntp *ntp);
uint64_t ap_monotonic_ns(void);
/* CPU time of the calling thread in microseconds (0 where the clock is
 * missing), and its scheduling priority, for the receive threads' timing
 * lines. */
uint64_t ap_thread_cpu_us(void);
int ap_thread_prio(void);
/* pthread_create for a thread whose audio_packet callback decodes: with a stack of its own size
 * (FAAD2 takes 46 KB of it on the SH4, counted; QNX's default is not known). */
int ap_decoder_thread_create(pthread_t *thread, void *(*main)(void *), void *arg);

/* Count, sum and maximum of a per-packet duration (microseconds) over one
 * timing-log window. */
struct ap_stat {
    unsigned n;
    unsigned long long sum;
    unsigned max;
};
static inline void ap_stat_add(struct ap_stat *s, unsigned long long v)
{
    s->n++;
    s->sum += v;
    if (v > s->max)
        s->max = (unsigned)v;
}
/* Average and maximum in milliseconds, for "%.1f". */
#define AP_STAT_AVG_MS(s) ((s).n ? (double)(s).sum / (s).n / 1000.0 : 0.0)
#define AP_STAT_MAX_MS(s) ((double)(s).max / 1000.0)
#define AP_TIMING_WINDOW_NS 5000000000ull  /* one timing line per stream every 5 s */

/* ---- ap_screen.c ---- */
struct ap_screen *ap_screen_open(struct ap_session *s, int type, const uint8_t key[32], int *port);
void ap_screen_close(struct ap_screen *screen);
/* Exposed for tests: rewrites 4-byte NAL lengths as Annex B start codes if the
 * whole buffer parses as length-prefixed units. */
void ap_screen_to_annexb(uint8_t *data, size_t len);
uint64_t ap_screen_sender_ns(const uint8_t header[128]);
int64_t ap_screen_latency_ns(int64_t ntp_now_ns, uint64_t sender_ns);

/* ---- ap_audio.c ---- */
/* Opens the sockets for one audio stream and returns the SETUP reply entry, or
 * NULL if the stream is declined. */
struct ap_audio *ap_audio_open(struct ap_session *s, int type, const struct ap_pl *request,
                               struct ap_pl **reply);
int ap_audio_type(const struct ap_audio *audio);
/* The stream's entry for the /feedback response. */
struct ap_pl *ap_audio_feedback(struct ap_audio *audio, uint64_t ntp_now);
int ap_audio_mic_send(struct ap_audio *audio, const uint8_t *payload, size_t len, int samples);
void ap_audio_close(struct ap_audio *audio);

/* ---- ap_buffered.c ---- */
/* Listens for the buffered audio connection (stream 103) and returns the SETUP
 * reply entry, or NULL if the stream is declined. */
struct ap_buffered *ap_buffered_open(struct ap_session *s, const struct ap_pl *request,
                                     struct ap_pl **reply);
/* SETRATEANCHORTIME, SETRATE, GETANCHOR, FLUSHBUFFERED with their decoded
 * body. Returns the plist to answer with, or NULL for an empty 200. */
struct ap_pl *ap_buffered_control(struct ap_buffered *b, const char *method,
                                  const struct ap_pl *body);
struct ap_pl *ap_buffered_feedback(struct ap_buffered *b, uint64_t ntp_now);
void ap_buffered_close(struct ap_buffered *b);
/* Exposed for tests: opens one frame body (the bytes after its 2-byte length)
 * in place with the stream key. Returns 0 with the RTP sequence and timestamp
 * and the access unit, or -1 (too short, not RTP v2, or the tag fails). */
int ap_buffered_open_frame(const uint8_t key[32], uint8_t *body, size_t len, uint16_t *sequence,
                           uint32_t *timestamp, const uint8_t **payload, size_t *payload_len);

/* ---- ap_iap.c ---- */
struct ap_iap *ap_iap_open(struct ap_session *s, const uint8_t key[32], int *port);
/* The stream to hand to the iAP2 side. Call once. */
struct cp_stream *ap_iap_stream(struct ap_iap *iap);
void ap_iap_close(struct ap_iap *iap);

#endif
