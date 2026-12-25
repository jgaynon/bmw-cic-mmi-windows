/*
 * One control connection from the phone, following DiPlay's AirPlaySession and
 * the SETUP half of CarPlayMediaEngine.
 *
 * The control thread reads RTSP requests (encrypted once pair-verify is done),
 * answers them, and owns every stream the phone sets up. A second connection,
 * which the phone opens to the event port we return from SETUP, runs the other
 * way round: there we send "POST /command" requests (HID reports, iAP2 data,
 * key-frame requests) and the phone answers.
 */
#include <ctype.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>

#include "ap_internal.h"

#define TAG "airplay"

#define CT_PLIST "application/x-apple-binary-plist"
#define CT_PAIRING "application/pairing+tlv8"
#define CT_OCTET "application/octet-stream"

#define READ_CHUNK 16384
/* The most a control request (headers and body) may be: its bodies are plists and pairing TLVs of a few KB. Bigger,
 * the session is closed instead of growing the buffer without end. */
#define CONTROL_MSG_MAX (1024u * 1024u)

/* ---- small helpers ---- */

void ap_server_state(struct airplay_server *server, enum airplay_state state)
{
    static const char *const names[] = {"LISTENING", "CONNECTED", "VERIFIED",
                                        "SETUP",     "ACTIVE",    "DISCONNECTED"};
    LOGI(TAG, "state -> %s", names[state]);
    if (server->cb.session_state)
        server->cb.session_state(server->user, state);
}

void ap_session_kill(struct ap_session *s, const char *reason)
{
    if (!atomic_exchange(&s->closed, true))
        LOGI(TAG, "session %d closing: %s", s->id, reason);
    /* Wakes the control thread, which does the actual teardown. */
    ap_net_shutdown(s->fd);
}

int ap_session_stream_key(struct ap_session *s, uint64_t id, const char *label, uint8_t key[32])
{
    char salt[48];
    if (!s->pair_verify.started) {
        LOGE(TAG, "stream key requested before pair-verify; no shared secret");
        return -1;
    }
    snprintf(salt, sizeof(salt), "DataStream-Salt%llu", (unsigned long long)id);
    LOGD(TAG, "deriving stream key salt=%s info=%s", salt, label);
    return ap_hkdf(s->pair_verify.shared, 32, salt, label, key, 32);
}

static bool ends_with(const char *text, const char *suffix)
{
    size_t a = strlen(text), b = strlen(suffix);
    return a >= b && strcasecmp(text + a - b, suffix) == 0;
}

static void log_plist(enum cp_log_level level, const char *label, const struct ap_pl *pl)
{
    if (level > cp_log_threshold)
        return;
    char *text = ap_pl_dump(pl);
    cp_log(level, TAG, "%s %s", label, text ? text : "?");
    free(text);
}

/* Warns about dictionary keys this port does not look at, with their values,
 * so that a capture from a real phone shows what is being ignored. */
static void warn_unused_keys(const struct ap_pl *dict, const char *const *known, const char *what)
{
    if (!dict || dict->type != AP_PL_DICT)
        return;
    for (size_t i = 0; i < dict->count; i++) {
        bool used = false;
        for (const char *const *k = known; *k; k++)
            if (strcmp(*k, dict->keys[i]) == 0)
                used = true;
        if (!used) {
            char *text = ap_pl_dump(dict->items[i]);
            LOGW(TAG, "%s: key not handled: %s=%s", what, dict->keys[i], text ? text : "?");
            free(text);
        }
    }
}

/* ---- event connection ---- */

int ap_session_command(struct ap_session *s, struct ap_pl *command)
{
    uint8_t *body = NULL;
    size_t body_len = 0;
    struct ap_buf plain = {0}, wire = {0};
    char head[160];
    const char *type = ap_pl_get_str(command, "type");
    bool hid = type && strcmp(type, "hidSendReport") == 0;
    int rc = -1;

    if (ap_bplist_encode(command, &body, &body_len) != 0) {
        ap_pl_free(command);
        return -1;
    }
    pthread_mutex_lock(&s->ev_lock);
    if (s->ev_fd < 0) {
        rc = -2;
    } else {
        int n = snprintf(head, sizeof(head),
                         "POST /command RTSP/1.0\r\nContent-Type: " CT_PLIST
                         "\r\nContent-Length: %zu\r\nCSeq: %u\r\n\r\n",
                         body_len, ++s->ev_cseq);
        if (ap_buf_append(&plain, head, (size_t)n) == 0 &&
            ap_buf_append(&plain, body, body_len) == 0 &&
            ap_cipher_encrypt(&s->ev_cipher, plain.data, plain.len, &wire) == 0 &&
            ap_net_send_all(s->ev_fd, wire.data, wire.len) == 0)
            rc = 0;
        /* Input reports arrive at touch-move rate; keep them out of DEBUG,
         * except the first 20 at INFO so initial knob/touch delivery is visible. */
        static unsigned hid_logged;
        cp_log(hid ? (hid_logged < 20 ? CP_LOG_INFO : CP_LOG_TRACE) : CP_LOG_DEBUG, TAG,
               "event tx POST /command type=%s cseq=%u %s", type ? type : "?", s->ev_cseq,
               rc == 0 ? "sent" : "FAILED");
        if (hid && hid_logged < 20) {
            const struct ap_pl *r = ap_pl_get(command, "hidReport");
            hid_logged++;
            if (r && r->type == AP_PL_DATA)
                cp_log_hex(CP_LOG_INFO, TAG, "  hidReport", r->data, r->len, 16);
        }
        if (!hid)
            log_plist(CP_LOG_TRACE, "event tx body", command);
    }
    pthread_mutex_unlock(&s->ev_lock);
    if (rc == -1) {
        LOGW(TAG, "event command type=%s could not be written", type ? type : "?");
        ap_session_kill(s, "event channel write failed");
    }
    free(body);
    ap_buf_free(&plain);
    ap_buf_free(&wire);
    ap_pl_free(command);
    return rc;
}

int ap_session_hid_report(struct ap_session *s, int uid, const uint8_t *report, size_t len)
{
    char uuid[16];
    struct ap_pl *command = ap_pl_dict();
    snprintf(uuid, sizeof(uuid), "%x", uid);
    ap_pl_set(command, "type", ap_pl_str("hidSendReport"));
    ap_pl_set(command, "uuid", ap_pl_str(uuid));
    ap_pl_set(command, "hidReport", ap_pl_data(report, len));
    return ap_session_command(s, command);
}

static void send_night_mode(struct ap_session *s)
{
    int night = atomic_load(&s->server->night_mode);
    if (night < 0)
        return;
    struct ap_pl *command = ap_pl_dict(), *params = ap_pl_dict();
    ap_pl_set(params, "nightMode", ap_pl_bool(night != 0));
    ap_pl_set(command, "type", ap_pl_str("setNightMode"));
    ap_pl_set(command, "params", params);
    ap_session_command(s, command);
}

/* Handles what the phone sends on the event connection: mostly its replies to
 * our commands, which only need logging. */
static void event_message(struct ap_session *s, const struct ap_rtsp_msg *msg)
{
    if (strncmp(msg->method, "RTSP/", 5) == 0 || strncmp(msg->method, "HTTP/", 5) == 0) {
        const char *cseq = ap_rtsp_header(msg, "cseq");
        int status = atoi(msg->path);
        /* The status sits where a request has its path. */
        if (status != 200)
            LOGW(TAG, "event rx: phone answered command cseq=%s with status %s", cseq ? cseq : "-",
                 msg->path);
        else if (msg->body_len == 0)
            LOGT(TAG, "event rx reply cseq=%s status=200", cseq ? cseq : "-");
        if (msg->body_len > 0) {
            struct ap_pl *pl = ap_bplist_decode(msg->body, msg->body_len);
            if (pl) {
                char *text = ap_pl_dump(pl);
                LOGI(TAG, "event rx reply cseq=%s status=%d %s", cseq ? cseq : "-", status,
                     text ? text : "?");
                free(text);
                ap_pl_free(pl);
            }
        }
        return;
    }
    const char *cseq = ap_rtsp_header(msg, "cseq");
    LOGW(TAG, "event rx request %s %s cseq=%s body=%zu: not handled, answering 200", msg->method,
         ap_rtsp_log_path(msg), cseq ? cseq : "-", msg->body_len);
    struct ap_pl *pl = ap_bplist_decode(msg->body, msg->body_len);
    if (pl)
        log_plist(CP_LOG_WARN, "event rx request body", pl);
    else if (msg->body_len)
        cp_log_hex(CP_LOG_WARN, TAG, "event rx request body", msg->body, msg->body_len, 256);
    ap_pl_free(pl);

    struct ap_buf plain = {0}, wire = {0};
    ap_rtsp_response(&plain, msg, 200, NULL, NULL, 0);
    pthread_mutex_lock(&s->ev_lock);
    if (s->ev_fd >= 0 && ap_cipher_encrypt(&s->ev_cipher, plain.data, plain.len, &wire) == 0)
        ap_net_send_all(s->ev_fd, wire.data, wire.len);
    pthread_mutex_unlock(&s->ev_lock);
    ap_buf_free(&plain);
    ap_buf_free(&wire);
}

static void *event_main(void *arg)
{
    struct ap_session *s = arg;
    struct ap_addr peer;
    uint8_t read_key[32], write_key[32];
    uint8_t chunk[READ_CHUNK];
    struct ap_buf sealed = {0}, plain = {0};

    int fd = AP_NET_ACCEPT_TIMEOUT;
    while (!atomic_load(&s->closed) && fd == AP_NET_ACCEPT_TIMEOUT)
        fd = ap_net_accept(s->ev_listen_fd, AP_POLL_MS, &peer);
    if (fd < 0)
        return NULL;
    ap_net_tcp_tune(fd);
    LOGI(TAG, "event connection accepted");

    /* Named from the phone's side: it reads what we encrypt with "Write". */
    ap_hkdf(s->pair_verify.shared, 32, "Events-Salt", "Events-Read-Encryption-Key", read_key, 32);
    ap_hkdf(s->pair_verify.shared, 32, "Events-Salt", "Events-Write-Encryption-Key", write_key, 32);
    LOGI(TAG, "event keys derived (salt Events-Salt); event channel ready");
    pthread_mutex_lock(&s->ev_lock);
    ap_cipher_init(&s->ev_cipher, read_key, write_key);
    s->ev_fd = fd;
    pthread_mutex_unlock(&s->ev_lock);
    send_night_mode(s);

    while (!atomic_load(&s->closed)) {
        int n = ap_net_recv(fd, chunk, sizeof(chunk), AP_POLL_MS);
        if (n == AP_NET_CLOSED)
            break;
        if (n == AP_NET_TIMEOUT)
            continue;
        if (ap_buf_append(&sealed, chunk, (size_t)n) != 0 ||
            ap_cipher_decrypt(&s->ev_cipher, &sealed, &plain) != 0) {
            LOGE(TAG, "event decrypt failed encrypted=%zu", sealed.len);
            break;
        }
        struct ap_rtsp_msg msg;
        size_t used;
        while ((used = ap_rtsp_parse(plain.data, plain.len, &msg)) > 0) {
            event_message(s, &msg);
            ap_buf_consume(&plain, used);
        }
    }
    LOGI(TAG, "event connection closed");
    pthread_mutex_lock(&s->ev_lock);
    s->ev_fd = -1;
    pthread_mutex_unlock(&s->ev_lock);
    ap_net_close(fd);
    ap_buf_free(&sealed);
    ap_buf_free(&plain);
    /* Without the event channel there is no input and no iAP2: start over. */
    if (!atomic_load(&s->closed))
        ap_session_kill(s, "event connection lost");
    return NULL;
}

static void *keepalive_main(void *arg)
{
    struct ap_session *s = arg;
    uint8_t buf[512];
    while (!atomic_load(&s->closed))
        if (ap_net_recvfrom(s->keepalive_fd, buf, sizeof(buf), AP_POLL_MS, NULL) == AP_NET_CLOSED)
            break;
    return NULL;
}

/* ---- stream bookkeeping ---- */

/* Streams are unhooked under the server lock because input and microphone
 * calls reach them from other threads through the server. */
static struct ap_audio *detach_audio(struct ap_session *s, int index)
{
    pthread_mutex_lock(&s->server->lock);
    struct ap_audio *a = s->audio[index];
    s->audio[index] = NULL;
    pthread_mutex_unlock(&s->server->lock);
    return a;
}

static void close_stream_type(struct ap_session *s, int type)
{
    if (type == AIRPLAY_STREAM_MAIN_SCREEN && s->screen) {
        atomic_store(&s->screen_open, false);
        ap_screen_close(s->screen);
        s->screen = NULL;
    } else if (type == AIRPLAY_STREAM_ALT_SCREEN && s->alt_screen) {
        ap_screen_close(s->alt_screen);
        s->alt_screen = NULL;
    } else if (type == AP_STREAM_DATA && s->iap) {
        ap_iap_close(s->iap);
        s->iap = NULL;
        s->iap_pending = false;
    } else if (type == AP_STREAM_BUFFERED_AUDIO) {
        ap_buffered_close(s->buffered);
        s->buffered = NULL;
    } else {
        for (int i = 0; i < AP_MAX_AUDIO; i++)
            if (s->audio[i] && ap_audio_type(s->audio[i]) == type)
                ap_audio_close(detach_audio(s, i));
    }
}

static void close_all_streams(struct ap_session *s)
{
    close_stream_type(s, AIRPLAY_STREAM_MAIN_SCREEN);
    close_stream_type(s, AIRPLAY_STREAM_ALT_SCREEN);
    close_stream_type(s, AP_STREAM_DATA);
    close_stream_type(s, AP_STREAM_BUFFERED_AUDIO);
    for (int i = 0; i < AP_MAX_AUDIO; i++)
        if (s->audio[i])
            ap_audio_close(detach_audio(s, i));
}

/* ---- SETUP ---- */

static bool server_has_cluster(const struct airplay_server *server)
{
    return server->cfg.cluster_width_px > 0 && server->cfg.cluster_height_px > 0;
}

static struct ap_pl *setup_screen(struct ap_session *s, int type, const struct ap_pl *stream)
{
    uint64_t id;
    uint8_t key[32];
    int port = 0;
    if (!ap_pl_get_uint(stream, "streamConnectionID", &id) ||
        ap_session_stream_key(s, id, "DataStream-Output-Encryption-Key", key) != 0) {
        LOGW(TAG, "screen stream type=%d dataPort=rejected (no streamConnectionID or key)", type);
        return NULL;
    }
    close_stream_type(s, type);
    struct ap_screen **slot = type == AIRPLAY_STREAM_ALT_SCREEN ? &s->alt_screen : &s->screen;
    *slot = ap_screen_open(s, type, key, &port);
    if (!*slot) {
        LOGE(TAG, "screen stream type=%d could not listen", type);
        return NULL;
    }
    if (type == AIRPLAY_STREAM_MAIN_SCREEN) {
        atomic_store(&s->screen_open, true);
        /* A SETUP 110 alone does not give the phone Main Screen. After our Take, until the phone says it holds the
         * screen again (modesChanged), the stream is the late answer to an earlier Untake: the phone closes it again
         * at once, and that close must not end the session (car log: SETUP 1.1 s after an Untake, 170 ms after the
         * Take that followed it, closed 10 ms later with no frame). */
        int owner = atomic_load(&s->screen_owner);
        if (atomic_load(&s->screen_asked) && owner != AP_SCREEN_OWNER_PHONE)
            LOGI(TAG, "screen stream type=%d set up while Main Screen is ours (the phone %s): Main Screen stays "
                      "taken",
                 type, owner == AP_SCREEN_OWNER_ACCESSORY ? "said so" : "has not answered our Take yet");
        else
            atomic_store(&s->screen_taken, false);
        atomic_store(&s->server->screen_setups, atomic_load(&s->server->screen_setups) + 1);
    }
    LOGI(TAG, "screen stream type=%d connectionID=%llu dataPort=%d (TCP, waiting for the phone)",
         type, (unsigned long long)id, port);
    struct ap_pl *reply = ap_pl_dict();
    ap_pl_set(reply, "type", ap_pl_uint((uint64_t)type));
    ap_pl_set(reply, "dataPort", ap_pl_uint((uint64_t)port));
    return reply;
}

static struct ap_pl *setup_audio(struct ap_session *s, int type, const struct ap_pl *stream)
{
    struct ap_pl *reply = NULL;
    int slot = -1;
    /* A repeated SETUP for the same type replaces the earlier stream. */
    close_stream_type(s, type);
    for (int i = 0; i < AP_MAX_AUDIO && slot < 0; i++)
        if (!s->audio[i])
            slot = i;
    if (slot < 0) {
        LOGW(TAG, "audio stream type=%d declined: too many audio streams", type);
        return NULL;
    }
    struct ap_audio *a = ap_audio_open(s, type, stream, &reply);
    pthread_mutex_lock(&s->server->lock);
    s->audio[slot] = a;
    pthread_mutex_unlock(&s->server->lock);
    return reply;
}

/* CarPlayMediaEngine.onBufferedAudio. A repeated SETUP replaces the stream. */
static struct ap_pl *setup_buffered(struct ap_session *s, const struct ap_pl *stream)
{
    struct ap_pl *reply = NULL;
    close_stream_type(s, AP_STREAM_BUFFERED_AUDIO);
    s->buffered = ap_buffered_open(s, stream, &reply);
    return reply;
}

static struct ap_pl *setup_data(struct ap_session *s, const struct ap_pl *stream)
{
    const char *uuid = ap_pl_get_str(stream, "clientTypeUUID");
    uint64_t seed, id;
    uint8_t key[32];
    char salt[48];
    int port = 0;
    if (!uuid || strcasecmp(uuid, AP_IAP_DATASTREAM_UUID) != 0) {
        LOGW(TAG, "data stream clientTypeUUID=%s is not the iAP channel; declined",
             uuid ? uuid : "(none)");
        return NULL;
    }
    if (!s->pair_verify.started || !ap_pl_get_uint(stream, "seed", &seed)) {
        LOGW(TAG, "iAP data stream without seed or shared secret; declined");
        return NULL;
    }
    /* Unlike screen and audio, this key is salted with "seed". */
    snprintf(salt, sizeof(salt), "DataStream-Salt%llu", (unsigned long long)seed);
    ap_hkdf(s->pair_verify.shared, 32, salt, "DataStream-Output-Encryption-Key", key, 32);
    close_stream_type(s, AP_STREAM_DATA);
    s->iap = ap_iap_open(s, key, &port);
    if (!s->iap) {
        LOGE(TAG, "iAP tunnel could not listen");
        return NULL;
    }
    s->iap_pending = true;
    LOGI(TAG, "iAP data stream uuid=%s seed=%llu dataPort=%d (TCP, key salt DataStream-Salt<seed>)",
         uuid, (unsigned long long)seed, port);
    struct ap_pl *reply = ap_pl_dict();
    ap_pl_set(reply, "type", ap_pl_uint(AP_STREAM_DATA));
    ap_pl_set(reply, "streamID", ap_pl_uint(1));
    ap_pl_set(reply, "dataPort", ap_pl_uint((uint64_t)port));
    if (ap_pl_get_uint(stream, "streamConnectionID", &id))
        ap_pl_set(reply, "streamConnectionID", ap_pl_uint(id));
    return reply;
}

static struct ap_pl *setup_streams(struct ap_session *s, const struct ap_pl *streams)
{
    static const char *const known[] = {"type",           "streamConnectionID", "audioType",
                                        "audioFormat",    "audioLatencyMs",     "dataPort",       "controlPort",
                                        "clientTypeUUID", "seed",               "shk",
                                        "ct",             "spf",                "clientID",
                                        NULL};
    struct ap_pl *replies = ap_pl_array();
    for (size_t i = 0; i < streams->count; i++) {
        const struct ap_pl *stream = streams->items[i];
        uint64_t type64;
        if (!ap_pl_get_uint(stream, "type", &type64))
            continue;
        int type = (int)type64;
        struct ap_pl *reply = NULL;
        LOGI(TAG, "SETUP stream type=%d", type);
        log_plist(CP_LOG_DEBUG, "SETUP stream request", stream);
        warn_unused_keys(stream, known, "SETUP stream");
        switch (type) {
        case AIRPLAY_STREAM_MAIN_SCREEN:
            reply = setup_screen(s, type, stream);
            break;
        case AIRPLAY_STREAM_ALT_SCREEN:
            if (server_has_cluster(s->server))
                reply = setup_screen(s, type, stream);
            else
                LOGW(TAG, "stream type=%d (alternate screen) declined: no cluster display", type);
            break;
        case AIRPLAY_STREAM_MAIN_AUDIO:
        case AIRPLAY_STREAM_ALT_AUDIO:
        case AIRPLAY_STREAM_MAIN_HIGH_AUDIO:
            reply = setup_audio(s, type, stream);
            break;
        case AP_STREAM_DATA:
            reply = setup_data(s, stream);
            break;
        case AP_STREAM_BUFFERED_AUDIO:
            if (s->server->cfg.main_buffered)
                reply = setup_buffered(s, stream);
            else
                LOGW(TAG, "stream type=%d (buffered audio) not offered; declined", type);
            LOGI(TAG, "buffered audio stream accepted=%d", reply != NULL);
            break;
        default:
            LOGW(TAG, "unsupported stream type=%d; declined", type);
            break;
        }
        if (reply)
            ap_pl_append(replies, reply);
    }
    return replies;
}

static struct ap_pl *setup_session(struct ap_session *s, const struct ap_pl *req)
{
    static const char *const known[] = {"name",       "deviceID",          "macAddress", "model",
                                        "osVersion",  "sourceVersion",     "timingPort",
                                        "keepAliveLowPower", "features",   NULL};
    struct airplay_server *server = s->server;
    const char *bind = server->cfg.listen_address;
    const char *model = ap_pl_get_str(req, "model");
    const char *os = ap_pl_get_str(req, "osVersion"), *src = ap_pl_get_str(req, "sourceVersion");
    uint64_t timing_port = 0, low_power = 0;
    const struct ap_pl *lp = ap_pl_get(req, "keepAliveLowPower");

    LOGI(TAG, "SETUP session: phone model=%s osVersion=%s sourceVersion=%s", model ? model : "",
         os ? os : "", src ? src : "");
    warn_unused_keys(req, known, "SETUP session");
    if (server->cb.phone_ids) { /* read for the callback only: never logged */
        const char *device = ap_pl_get_str(req, "deviceID"), *mac = ap_pl_get_str(req, "macAddress");
        server->cb.phone_ids(server->user, device ? device : "", mac ? mac : "");
    }

    ap_pl_get_uint(req, "timingPort", &timing_port);
    if (!s->ntp) {
        s->ntp = ap_ntp_open(bind, &s->timing_port);
        if (s->ntp)
            ap_ntp_start(s->ntp, &s->peer, (int)timing_port);
    }
    if (s->ev_listen_fd < 0) {
        s->ev_listen_fd = ap_net_tcp_listen(bind, 0, &s->ev_port);
        if (s->ev_listen_fd >= 0)
            s->ev_thread_started = pthread_create(&s->ev_thread, NULL, event_main, s) == 0;
    }
    if (!s->ntp || !s->ev_thread_started) {
        LOGE(TAG, "SETUP session: could not open the timing or event port");
        return NULL;
    }
    LOGI(TAG, "SETUP session: timingPort=%d (UDP, phone's is %d) eventPort=%d (TCP)",
         s->timing_port, (int)timing_port, s->ev_port);

    struct ap_pl *reply = ap_pl_dict();
    ap_pl_set(reply, "timingPort", ap_pl_uint((uint64_t)s->timing_port));
    ap_pl_set(reply, "eventPort", ap_pl_uint((uint64_t)s->ev_port));
    if (lp && ((lp->type == AP_PL_BOOL && lp->b) || (ap_pl_get_uint(req, "keepAliveLowPower",
                                                                    &low_power) && low_power == 1))) {
        if (s->keepalive_fd < 0) {
            s->keepalive_fd = ap_net_udp_open(bind, &s->keepalive_port);
            if (s->keepalive_fd >= 0)
                s->keepalive_started =
                    pthread_create(&s->keepalive_thread, NULL, keepalive_main, s) == 0;
        }
        LOGI(TAG, "SETUP session: keepAlivePort=%d (UDP)", s->keepalive_port);
        ap_pl_set(reply, "keepAlivePort", ap_pl_uint((uint64_t)s->keepalive_port));
    }
    /* AirPlaySessionKt.setupEnabledFeatures, minus the options not offered. */
    struct ap_pl *features = ap_pl_array();
    if (server->cfg.hevc)
        ap_pl_append(features, ap_pl_str("hevc"));
    ap_pl_append(features, ap_pl_str("iAPChannel"));
    ap_pl_append(features, ap_pl_str("viewAreas"));
    if (server_has_cluster(server))
        ap_pl_append(features, ap_pl_str("altScreen"));
    /* Only when the phone proposed it, as DiPlay. */
    const struct ap_pl *proposed = ap_pl_get(req, "features");
    bool offered = false;
    for (size_t i = 0; proposed && proposed->type == AP_PL_ARRAY && i < proposed->count; i++) {
        const struct ap_pl *f = proposed->items[i];
        if (f && f->type == AP_PL_STRING && strcmp((const char *)f->data, "mainBuffered") == 0)
            offered = true;
    }
    s->main_buffered = server->cfg.main_buffered && offered;
    if (s->main_buffered)
        ap_pl_append(features, ap_pl_str("mainBuffered"));
    LOGI(TAG, "SETUP session: phone %s mainBuffered; %s", offered ? "proposed" : "did not propose",
         s->main_buffered ? "enabled" : server->cfg.main_buffered ? "not enabled" : "not offered");
    for (const char *p = server->cfg.probe_features; p && *p;) {
        char name[64];
        size_t n = strcspn(p, ",");
        snprintf(name, sizeof(name), "%.*s", (int)n, p);
        if (*name) {
            LOGW(TAG, "SETUP session: enabling unimplemented feature \"%s\" (probe)", name);
            ap_pl_append(features, ap_pl_str(name));
        }
        p += n + (p[n] == ',');
    }
    ap_pl_set(reply, "enabledFeatures", features);
    ap_server_state(server, AIRPLAY_STATE_SETUP);
    return reply;
}

/* Returns the HTTP status and fills body for a SETUP request. */
static int handle_setup(struct ap_session *s, const struct ap_rtsp_msg *req, struct ap_buf *body)
{
    struct ap_pl *pl = ap_bplist_decode(req->body, req->body_len);
    if (!pl || pl->type != AP_PL_DICT) {
        LOGE(TAG, "SETUP plist decode failed body=%zu", req->body_len);
        /* Only the 8 byte header (bplist00 or not): the body has the phone's name and addresses. */
        cp_log_hex(CP_LOG_WARN, TAG, "SETUP body", req->body, req->body_len, 8);
        ap_pl_free(pl);
        return 400;
    }
    log_plist(CP_LOG_DEBUG, "SETUP request", pl);
    const struct ap_pl *streams = ap_pl_get(pl, "streams");
    struct ap_pl *reply;
    if (streams && streams->type == AP_PL_ARRAY) {
        reply = ap_pl_dict();
        ap_pl_set(reply, "streams", setup_streams(s, streams));
    } else {
        reply = setup_session(s, pl);
    }
    ap_pl_free(pl);
    if (!reply)
        return 500;
    log_plist(CP_LOG_DEBUG, "SETUP response", reply);
    uint8_t *out = NULL;
    size_t out_len = 0;
    int rc = ap_bplist_encode(reply, &out, &out_len);
    ap_pl_free(reply);
    if (rc != 0)
        return 500;
    ap_buf_append(body, out, out_len);
    free(out);
    return 200;
}

/* ---- TEARDOWN, /command, /feedback, /info ---- */

static void handle_teardown(struct ap_session *s, const struct ap_rtsp_msg *req)
{
    struct ap_pl *pl = ap_bplist_decode(req->body, req->body_len);
    const struct ap_pl *streams = ap_pl_get(pl, "streams");
    int closed = 0, listed = 0;
    if (pl)
        log_plist(CP_LOG_INFO, "TEARDOWN request", pl);
    if (streams && streams->type == AP_PL_ARRAY) {
        for (size_t i = 0; i < streams->count; i++) {
            uint64_t type, stream_id;
            if (!ap_pl_get_uint(streams->items[i], "type", &type))
                continue;
            listed++;
            /* Several data streams share type 130; only streamID 1 is ours. */
            if (type == AP_STREAM_DATA &&
                ap_pl_get_uint(streams->items[i], "streamID", &stream_id) && stream_id != 1)
                continue;
            LOGI(TAG, "TEARDOWN stream type=%d", (int)type);
            close_stream_type(s, (int)type);
            closed++;
        }
    }
    /* No stream list means the whole session's streams go. The control
     * connection stays; the phone closes it itself. */
    if (listed == 0) {
        LOGI(TAG, "TEARDOWN all streams");
        close_all_streams(s);
        if (s->server->cb.teardown_all)
            s->server->cb.teardown_all(s->server->user);
    }
    (void)closed;
    ap_pl_free(pl);
}

/* modesChanged's resources: who holds Main Screen (resourceID 1) now. When the phone gives it to us after our Take
 * and a stream set up in the meantime had cleared screen_taken, it is set again, so the phone's close of that
 * stream is taken as the answer to the Take and not as the session's end. */
static void screen_owner_changed(struct ap_session *s, const struct ap_pl *resources)
{
    if (!resources || resources->type != AP_PL_ARRAY)
        return;
    for (size_t i = 0; i < resources->count; i++) {
        const struct ap_pl *res = resources->items[i];
        uint64_t id = 0, entity = 0;
        if (!res || res->type != AP_PL_DICT || !ap_pl_get_uint(res, "resourceID", &id) || id != 1 ||
            !ap_pl_get_uint(res, "entity", &entity))
            continue;
        if (entity != AP_SCREEN_OWNER_PHONE && entity != AP_SCREEN_OWNER_ACCESSORY)
            return;
        atomic_store(&s->screen_owner, (int)entity);
        if (entity == AP_SCREEN_OWNER_ACCESSORY && atomic_load(&s->screen_asked) &&
            !atomic_load(&s->screen_taken)) {
            atomic_store(&s->screen_taken, true);
            LOGI(TAG, "the phone gave Main Screen to us after a stream set up: Main Screen taken again");
        }
        return;
    }
}

static void handle_command(struct ap_session *s, const struct ap_rtsp_msg *req)
{
    struct airplay_server *server = s->server;
    struct ap_pl *pl = ap_bplist_decode(req->body, req->body_len);
    const char *type = ap_pl_get_str(pl, "type");
    const struct ap_pl *params = ap_pl_get(pl, "params");
    const char *stream_id = ap_rtsp_header(req, "x-apple-streamid");
    char *text = ap_pl_dump(params);

    if (!type)
        type = "";
    if (stream_id) {
        /* Remote-control messages for video playback, which is not offered. */
        LOGW(TAG, "command for data stream %s not handled: %s", stream_id, text ? text : "?");
    } else if (strcmp(type, "modesChanged") == 0) {
        LOGI(TAG, "command type=%s params=%s", type, text ? text : "?");
        screen_owner_changed(s, ap_pl_get(params, "resources"));
        const struct ap_pl *states = ap_pl_get(params, "appStates");
        if (states && states->type == AP_PL_ARRAY && server->cb.phone_call) {
            for (size_t i = 0; i < states->count; i++) {
                const struct ap_pl *st = states->items[i];
                uint64_t app_id = 0;
                if (!st || st->type != AP_PL_DICT || !ap_pl_get_uint(st, "appStateID", &app_id) ||
                    app_id != 2)
                    continue;
                const struct ap_pl *val = ap_pl_get(st, "state");
                if (val && (val->type == AP_PL_BOOL || val->type == AP_PL_INT)) {
                    bool active = val->type == AP_PL_BOOL ? val->b : (val->u != 0);
                    server->cb.phone_call(server->user, active);
                }
            }
        }
    } else if (strcmp(type, "requestUI") == 0 || strcasecmp(type, "disableBluetooth") == 0) {
        LOGI(TAG, "command type=%s params=%s", type, text ? text : "?");
    } else {
        LOGW(TAG, "command type=%s params=%s: no built-in handling, passed to the callback", type,
             text ? text : "?");
        if (!pl && req->body_len)
            cp_log_hex(CP_LOG_WARN, TAG, "command body", req->body, req->body_len, 256);
    }
    if (!stream_id && server->cb.command)
        server->cb.command(server->user, type, text ? text : "");
    free(text);
    ap_pl_free(pl);
}

static void handle_feedback(struct ap_session *s, struct ap_buf *body)
{
    struct ap_pl *streams = ap_pl_array();
    uint64_t now = s->ntp ? ap_ntp_now(s->ntp) : 0;
    for (int i = 0; i < AP_MAX_AUDIO; i++)
        if (s->audio[i])
            ap_pl_append(streams, ap_audio_feedback(s->audio[i], now));
    if (s->buffered)
        ap_pl_append(streams, ap_buffered_feedback(s->buffered, now));
    if (streams->count > 0) {
        struct ap_pl *reply = ap_pl_dict();
        uint8_t *out = NULL;
        size_t out_len = 0;
        ap_pl_set(reply, "streams", streams);
        if (ap_bplist_encode(reply, &out, &out_len) == 0)
            ap_buf_append(body, out, out_len);
        free(out);
        ap_pl_free(reply);
    } else {
        ap_pl_free(streams);
    }
}

static int handle_info(struct ap_session *s, const struct ap_rtsp_msg *req, struct ap_buf *body)
{
    struct airplay_server *server = s->server;
    if (req->body_len) {
        struct ap_pl *q = ap_bplist_decode(req->body, req->body_len);
        log_plist(CP_LOG_INFO, "/info request", q);
        ap_pl_free(q);
    }
    struct ap_pl *info = ap_info_build(server);
    uint8_t *out = NULL;
    size_t out_len = 0;
    int rc = ap_bplist_encode(info, &out, &out_len);
    LOGI(TAG,
         "/info features=0x%llx display=%dx%d cluster=%dx%d sourceVersion=%s "
         "plist=%zu bytes",
         (unsigned long long)ap_info_features(&server->cfg), server->cfg.width_px,
         server->cfg.height_px, server->cfg.cluster_width_px, server->cfg.cluster_height_px,
         server->cfg.source_version, out_len);
    log_plist(CP_LOG_DEBUG, "/info response", info);
    ap_pl_free(info);
    if (rc != 0)
        return 500;
    ap_buf_append(body, out, out_len);
    free(out);
    return 200;
}

/* AirPlaySession's BUFFERED_AUDIO_METHODS: the phone's play/pause/seek for
 * stream 103 (ap_buffered.c). */
static bool is_buffered_method(const char *method)
{
    return strcmp(method, "SETRATE") == 0 || strcmp(method, "SETRATEANCHORTIME") == 0 ||
           strcmp(method, "GETANCHOR") == 0 || strcmp(method, "FLUSHBUFFERED") == 0;
}

/* Returns the status; body gets the anchor plist if there is one. Without a
 * buffered stream the answer is an empty 200, as DiPlay's. */
static int handle_buffered(struct ap_session *s, const struct ap_rtsp_msg *req, struct ap_buf *body)
{
    struct ap_pl *pl = NULL;
    bool getanchor = strcmp(req->method, "GETANCHOR") == 0;
    if (req->body_len || !getanchor) {
        pl = ap_bplist_decode(req->body, req->body_len);
        if (!pl || pl->type != AP_PL_DICT) {
            LOGW(TAG, "%s body is not a plist dictionary (%zu bytes): 400", req->method,
                 req->body_len);
            ap_pl_free(pl);
            return 400;
        }
    }
    struct ap_pl *reply = s->buffered ? ap_buffered_control(s->buffered, req->method, pl) : NULL;
    if (!getanchor) {
        char *in = ap_pl_dump(pl), *out = reply ? ap_pl_dump(reply) : NULL;
        LOGI(TAG, "%s %s -> %s%s", req->method, in ? in : "?", out ? out : "ok",
             s->buffered ? "" : " (no buffered stream)");
        free(in);
        free(out);
    }
    ap_pl_free(pl);
    if (reply) {
        uint8_t *out = NULL;
        size_t out_len = 0;
        int rc = ap_bplist_encode(reply, &out, &out_len);
        ap_pl_free(reply);
        if (rc != 0)
            return 500;
        ap_buf_append(body, out, out_len);
        free(out);
    }
    return 200;
}

static void warn_unhandled(const struct ap_rtsp_msg *req)
{
    LOGW(TAG, "request not handled, answering 200: %s %s %s body=%zu", req->method, ap_rtsp_log_path(req),
         req->protocol, req->body_len);
    for (int i = 0; i < req->nheaders; i++)
        LOGW(TAG, "  header %s", req->headers[i].name);
    struct ap_pl *pl = ap_bplist_decode(req->body, req->body_len);
    if (pl)
        log_plist(CP_LOG_WARN, "  body", pl);
    else if (req->body_len)
        cp_log_hex(CP_LOG_WARN, TAG, "  body", req->body, req->body_len, 256);
    ap_pl_free(pl);
}

/* Dispatch in the same order as AirPlaySession.handle: three methods first,
 * then by the end of the path. */
static int handle(struct ap_session *s, const struct ap_rtsp_msg *req, struct ap_buf *body,
                  const char **content_type)
{
    struct airplay_server *server = s->server;
    bool post = strcmp(req->method, "POST") == 0;
    *content_type = NULL;

    if (strcmp(req->method, "SETUP") == 0) {
        int status = handle_setup(s, req, body);
        if (status == 200)
            *content_type = CT_PLIST;
        return status;
    }
    if (strcmp(req->method, "TEARDOWN") == 0) {
        handle_teardown(s, req);
        return 200;
    }
    if (strcmp(req->method, "RECORD") == 0) {
        LOGI(TAG, "RECORD: session active");
        pthread_mutex_lock(&server->lock);
        server->active = s;
        pthread_mutex_unlock(&server->lock);
        if (!s->record_seen)
            ap_server_state(server, AIRPLAY_STATE_ACTIVE);
        s->record_seen = true;
        return 200;
    }
    if (server->cfg.main_buffered && is_buffered_method(req->method)) {
        int status = handle_buffered(s, req, body);
        if (status == 200 && body->len)
            *content_type = CT_PLIST;
        return status;
    }
    if (ends_with(req->path, "/pair-setup")) {
        ap_pair_setup_handle(s, req->body, req->body_len, body);
        *content_type = CT_PAIRING;
        return 200;
    }
    if (ends_with(req->path, "/pair-verify")) {
        ap_pair_verify_handle(s, req->body, req->body_len, body);
        *content_type = CT_PAIRING;
        return 200;
    }
    if (ends_with(req->path, "/auth-setup")) {
        if (ap_auth_setup_handle(server->cfg.mfi, req->body, req->body_len, body) != 0)
            return 400;
        *content_type = CT_OCTET;
        return 200;
    }
    if (ends_with(req->path, "/info")) {
        int status = handle_info(s, req, body);
        if (status == 200)
            *content_type = CT_PLIST;
        return status;
    }
    if (post && ends_with(req->path, "/command")) {
        handle_command(s, req);
        return 200;
    }
    if (post && ends_with(req->path, "/feedback")) {
        handle_feedback(s, body);
        if (body->len)
            *content_type = CT_PLIST;
        return 200;
    }
    warn_unhandled(req);
    return 200;
}

/* ---- control thread ---- */

static void after_responses_sent(struct ap_session *s)
{
    struct airplay_server *server = s->server;
    /* The phone connects the tunnel only after it has the SETUP response, so
     * the iAP2 side is told now rather than from inside the handler. */
    if (!s->iap_pending || !s->iap)
        return;
    s->iap_pending = false;
    if (server->cb.iap_tunnel) {
        LOGI(TAG, "iAP tunnel handed to the iAP2 layer");
        server->cb.iap_tunnel(server->user, ap_iap_stream(s->iap));
    } else {
        LOGW(TAG, "iAP tunnel set up but no iap_tunnel callback; iAP2 will not continue");
    }
}

static void session_cleanup(struct ap_session *s)
{
    struct airplay_server *server = s->server;
    atomic_store(&s->closed, true);
    pthread_mutex_lock(&server->lock);
    if (server->active == s)
        server->active = NULL;
    pthread_mutex_unlock(&server->lock);

    close_all_streams(s);
    /* The event thread sees closed within one poll interval. */
    pthread_mutex_lock(&s->ev_lock);
    ap_net_shutdown(s->ev_fd);
    pthread_mutex_unlock(&s->ev_lock);
    if (s->ev_thread_started)
        pthread_join(s->ev_thread, NULL);
    ap_net_close(s->ev_listen_fd);
    if (s->keepalive_started)
        pthread_join(s->keepalive_thread, NULL);
    ap_net_close(s->keepalive_fd);
    ap_ntp_close(s->ntp);
    s->ntp = NULL;
    ap_pair_setup_reset(&s->pair_setup);
    ap_srp_ahead_prepare(server); /* for the next connection */
    ap_net_close(s->fd);
    ap_server_state(server, AIRPLAY_STATE_DISCONNECTED);
}

static void *control_main(void *arg)
{
    struct ap_session *s = arg;
    struct airplay_server *server = s->server;
    struct ap_buf sealed = {0}, plain = {0}, body = {0}, response = {0}, wire = {0};
    uint8_t chunk[READ_CHUNK];
    const char *reason = "session closed";

    ap_server_state(server, AIRPLAY_STATE_CONNECTED);
    uint64_t last_rx_ns = ap_monotonic_ns();
    while (!atomic_load(&s->closed)) {
        int n = ap_net_recv(s->fd, chunk, sizeof(chunk), AP_POLL_MS);
        if (n == AP_NET_CLOSED) {
            if (!atomic_load(&s->closed))
                reason = "peer EOF";
            break;
        }
        if (n == AP_NET_TIMEOUT) {
            int idle_ms = server->cfg.screen_idle_timeout_ms;
            if (atomic_load(&s->screen_taken)) {
                last_rx_ns = ap_monotonic_ns();
            } else if (s->record_seen && idle_ms > 0 &&
                       ap_monotonic_ns() - last_rx_ns >= (uint64_t)(idle_ms + 5000) * 1000000ull) {
                reason = "control idle timeout";
                break;
            }
            continue;
        }
        last_rx_ns = ap_monotonic_ns();
        if (s->encrypted) {
            if (ap_buf_append(&sealed, chunk, (size_t)n) != 0 ||
                ap_cipher_decrypt(&s->cipher, &sealed, &plain) != 0) {
                LOGE(TAG, "control decrypt failed encrypted=%zu", sealed.len);
                reason = "control decrypt failed";
                break;
            }
        } else if (ap_buf_append(&plain, chunk, (size_t)n) != 0) {
            reason = "out of memory";
            break;
        }

        struct ap_rtsp_msg req;
        size_t used;
        bool failed = false;
        while (!failed && (used = ap_rtsp_parse(plain.data, plain.len, &req)) > 0) {
            const char *cseq = ap_rtsp_header(&req, "cseq");
            const char *content_type = NULL;
            /* Feedback (every 2 s) and commands would drown everything else. */
            bool chatty = ends_with(req.path, "/feedback") || ends_with(req.path, "/command");
            enum cp_log_level level = chatty ? CP_LOG_DEBUG : CP_LOG_INFO;
            cp_log(level, TAG, "rx %s %s cseq=%s body=%zu", req.method, ap_rtsp_log_path(&req),
                   cseq ? cseq : "-", req.body_len);
            cp_log_hex(CP_LOG_TRACE, TAG, "rx body", req.body, req.body_len, 512);

            body.len = 0;
            response.len = 0;
            wire.len = 0;
            int status = handle(s, &req, &body, &content_type);
            cp_log(status == 200 ? level : CP_LOG_WARN, TAG, "tx status=%d cseq=%s body=%zu",
                   status, cseq ? cseq : "-", body.len);
            cp_log_hex(CP_LOG_TRACE, TAG, "tx body", body.data, body.len, 512);
            if (status != 200)
                body.len = 0;
            ap_rtsp_response(&response, &req, status, status == 200 ? content_type : NULL,
                             body.data, body.len);
            const struct ap_buf *out = &response;
            if (s->encrypted) {
                if (ap_cipher_encrypt(&s->cipher, response.data, response.len, &wire) != 0)
                    failed = true;
                out = &wire;
            }
            if (failed || ap_net_send_all(s->fd, out->data, out->len) != 0) {
                reason = "control write failed";
                failed = true;
            }
            /* The response to the last pair-verify message is still in the
             * clear; everything after it is encrypted in both directions. */
            if (!failed && !s->encrypted && s->pair_verify.verified) {
                uint8_t read_key[32], write_key[32];
                ap_hkdf(s->pair_verify.shared, 32, "Control-Salt", "Control-Write-Encryption-Key",
                        read_key, 32);
                ap_hkdf(s->pair_verify.shared, 32, "Control-Salt", "Control-Read-Encryption-Key",
                        write_key, 32);
                ap_cipher_init(&s->cipher, read_key, write_key);
                s->encrypted = true;
                LOGI(TAG, "control encryption enabled (ChaCha20-Poly1305, salt Control-Salt)");
                ap_server_state(server, AIRPLAY_STATE_VERIFIED);
                /* Bytes already read past this request belong to the
                 * encrypted stream. */
                ap_buf_consume(&plain, used);
                if (plain.len) {
                    ap_buf_append(&sealed, plain.data, plain.len);
                    plain.len = 0;
                    if (ap_cipher_decrypt(&s->cipher, &sealed, &plain) != 0) {
                        reason = "control decrypt failed";
                        failed = true;
                    }
                }
                continue;
            }
            ap_buf_consume(&plain, used);
        }
        if (failed)
            break;
        if (plain.len > CONTROL_MSG_MAX) { /* one request still incomplete: refused before it fills the memory */
            reason = "control request too large";
            break;
        }
        after_responses_sent(s);
    }
    LOGI(TAG, "session %d control closing reason=%s", s->id, reason);
    session_cleanup(s);
    ap_buf_free(&sealed);
    ap_buf_free(&plain);
    ap_buf_free(&body);
    ap_buf_free(&response);
    ap_buf_free(&wire);
    atomic_store(&s->done, true);
    return NULL;
}

struct ap_session *ap_session_start(struct airplay_server *server, int id, int fd,
                                    const struct ap_addr *peer)
{
    struct ap_session *s = calloc(1, sizeof(*s));
    if (!s)
        return NULL;
    s->server = server;
    s->id = id;
    s->fd = fd;
    s->peer = *peer;
    s->ev_listen_fd = s->ev_fd = s->keepalive_fd = -1;
    pthread_mutex_init(&s->ev_lock, NULL);
    ap_net_tcp_tune(fd);
    if (pthread_create(&s->thread, NULL, control_main, s) != 0) {
        pthread_mutex_destroy(&s->ev_lock);
        free(s);
        return NULL;
    }
    return s;
}

void ap_session_join(struct ap_session *s)
{
    pthread_join(s->thread, NULL);
    pthread_mutex_destroy(&s->ev_lock);
    free(s);
}
