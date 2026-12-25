/*
 * The public face of the receiver: configuration, the listening socket and its
 * accept thread, the table of live sessions, and the input calls that route to
 * whichever session is current.
 */
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "ap_internal.h"

#define TAG "airplay"

#define DEFAULT_PORT 7000
#define LAST_FALLBACK_PORT 7010
#define ACCEPT_POLL_MS 250

static char *copy_or(const char *value, const char *fallback)
{
    return strdup(value && *value ? value : fallback);
}

static void free_config(struct airplay_config *cfg)
{
    free((char *)cfg->name);
    free((char *)cfg->device_id);
    free((char *)cfg->bluetooth_address);
    free((char *)cfg->model);
    free((char *)cfg->manufacturer);
    free((char *)cfg->source_version);
    free((char *)cfg->storage_dir);
    free((char *)cfg->listen_address);
    free((char *)cfg->cluster_url);
    free((char *)cfg->probe_features);
    free((char *)cfg->oem_icon_label);
    for (int i = 0; i < cfg->oem_icon_count && i < AIRPLAY_MAX_OEM_ICONS; i++)
        free((void *)cfg->oem_icons[i].data);
}

static int bind_control_port(struct airplay_server *server)
{
    const char *address = server->cfg.listen_address;
    int wanted = server->cfg.port;
    if (wanted > 0)
        return ap_net_tcp_listen(address, wanted, &server->port);
    if (wanted == 0) {
        /* AirPlayPortSelector: the well-known port, then its neighbours. */
        for (int port = DEFAULT_PORT; port <= LAST_FALLBACK_PORT; port++) {
            int fd = ap_net_tcp_listen(address, port, &server->port);
            if (fd >= 0) {
                if (port != DEFAULT_PORT)
                    LOGW(TAG, "AirPlay port %d is in use; listening on %d instead", DEFAULT_PORT,
                         port);
                return fd;
            }
        }
    }
    return ap_net_tcp_listen(address, 0, &server->port);
}

/* Joins sessions whose control thread has finished. Returns how many remain. */
static int reap_sessions(struct airplay_server *server)
{
    struct ap_session *finished[AP_MAX_SESSIONS];
    int nfinished = 0, remaining = 0;
    pthread_mutex_lock(&server->lock);
    for (int i = 0; i < AP_MAX_SESSIONS; i++) {
        struct ap_session *s = server->sessions[i];
        if (s && atomic_load(&s->done)) {
            finished[nfinished++] = s;
            server->sessions[i] = NULL;
        } else if (s) {
            remaining++;
        }
    }
    pthread_mutex_unlock(&server->lock);
    for (int i = 0; i < nfinished; i++)
        ap_session_join(finished[i]);
    if (nfinished > 0 && remaining == 0 && !atomic_load(&server->stopping))
        ap_server_state(server, AIRPLAY_STATE_LISTENING);
    return remaining;
}

static void *accept_main(void *arg)
{
    struct airplay_server *server = arg;
    while (!atomic_load(&server->stopping)) {
        struct ap_addr peer;
        reap_sessions(server);
        int fd = ap_net_accept(server->listen_fd, ACCEPT_POLL_MS, &peer);
        if (fd == AP_NET_ACCEPT_TIMEOUT)
            continue;
        if (fd < 0) {
            if (!atomic_load(&server->stopping))
                LOGE(TAG, "control listener failed; no further connections will be accepted");
            break;
        }

        /* DiPlay lets connections overlap (a phone reconnecting before the old
         * connection has timed out), so keep a few slots. */
        pthread_mutex_lock(&server->lock);
        int slot = -1;
        for (int i = 0; i < AP_MAX_SESSIONS && slot < 0; i++)
            if (!server->sessions[i])
                slot = i;
        int id = ++server->next_session_id;
        pthread_mutex_unlock(&server->lock);
        if (slot < 0) {
            LOGW(TAG, "TCP connection refused: %d sessions already open", AP_MAX_SESSIONS);
            ap_net_close(fd);
            continue;
        }
        LOGI(TAG, "TCP connection accepted (session %d)", id);
        struct ap_session *s = ap_session_start(server, id, fd, &peer);
        if (!s) {
            ap_net_close(fd);
            continue;
        }
        pthread_mutex_lock(&server->lock);
        server->sessions[slot] = s;
        pthread_mutex_unlock(&server->lock);
    }
    return NULL;
}

struct airplay_server *airplay_start(const struct airplay_config *config,
                                     const struct airplay_callbacks *callbacks, void *user)
{
    if (!config || config->width_px <= 0 || config->height_px <= 0) {
        LOGE(TAG, "airplay_start: display size is required");
        return NULL;
    }
    struct airplay_server *server = calloc(1, sizeof(*server));
    if (!server)
        return NULL;
    server->cfg = *config;
    server->cfg.name = copy_or(config->name, "CarPlay");
    server->cfg.model = copy_or(config->model, "CarPlay");
    server->cfg.manufacturer = copy_or(config->manufacturer, "CarPlay");
    server->cfg.source_version = copy_or(config->source_version, "950.7.1");
    server->cfg.device_id = config->device_id ? strdup(config->device_id) : NULL;
    server->cfg.bluetooth_address =
        config->bluetooth_address ? strdup(config->bluetooth_address) : NULL;
    server->cfg.storage_dir = config->storage_dir ? strdup(config->storage_dir) : NULL;
    server->cfg.listen_address = config->listen_address ? strdup(config->listen_address) : NULL;
    server->cfg.probe_features = config->probe_features ? strdup(config->probe_features) : NULL;
    server->cfg.cluster_url = copy_or(config->cluster_url, "maps:/car/instrumentcluster/map");
    server->cfg.oem_icon_label = copy_or(config->oem_icon_label, "Car");
    memset(server->cfg.oem_icons, 0, sizeof(server->cfg.oem_icons));
    server->cfg.oem_icon_count = 0;
    int want_icons = config->oem_icon_count;
    if (want_icons > AIRPLAY_MAX_OEM_ICONS)
        want_icons = AIRPLAY_MAX_OEM_ICONS;
    for (int i = 0; i < want_icons; i++) {
        const struct airplay_oem_icon *src = &config->oem_icons[i];
        if (!src->data || src->len == 0 || src->width_px <= 0 || src->height_px <= 0)
            continue;
        uint8_t *copy = malloc(src->len);
        if (!copy) {
            LOGW(TAG, "out of memory copying OEM icon %dx%d (%zu bytes)", src->width_px,
                 src->height_px, src->len);
            continue;
        }
        memcpy(copy, src->data, src->len);
        int idx = server->cfg.oem_icon_count++;
        server->cfg.oem_icons[idx] = *src;
        server->cfg.oem_icons[idx].data = copy;
    }
    if (server->cfg.entertainment_sample_rate != 44100)
        server->cfg.entertainment_sample_rate = 48000;
    if (callbacks)
        server->cb = *callbacks;
    server->user = user;
    atomic_store(&server->night_mode, -1);
    pthread_mutex_init(&server->lock, NULL);
    pthread_mutex_init(&server->pair_lock, NULL);
    pthread_mutex_init(&server->back_lock, NULL);
    ap_srp_ahead_init(server);
    if (!config->mfi)
        LOGW(TAG, "no MFi identity configured: /auth-setup will fail and a phone will not proceed");

    ap_identity_load(server);
    server->listen_fd = bind_control_port(server);
    if (server->listen_fd < 0) {
        LOGE(TAG, "could not bind the AirPlay control port");
        goto fail;
    }
    LOGI(TAG, "AirPlay receiver \"%s\" listening on %s port %d (source version %s, display %dx%d)",
         server->cfg.name, server->cfg.listen_address ? server->cfg.listen_address : "*",
         server->port, server->cfg.source_version, server->cfg.width_px, server->cfg.height_px);
    if (pthread_create(&server->accept_thread, NULL, accept_main, server) != 0) {
        ap_net_close(server->listen_fd);
        goto fail;
    }
    ap_server_state(server, AIRPLAY_STATE_LISTENING);
    ap_srp_ahead_prepare(server);
    return server;
fail:
    ap_srp_ahead_free(server);
    pthread_mutex_destroy(&server->lock);
    pthread_mutex_destroy(&server->pair_lock);
    pthread_mutex_destroy(&server->back_lock);
    free_config(&server->cfg);
    free(server);
    return NULL;
}

void airplay_stop(struct airplay_server *server)
{
    if (!server)
        return;
    atomic_store(&server->stopping, true);
    airplay_screen_back_cancel(server); /* uses the sessions: before they go */
    pthread_join(server->accept_thread, NULL);
    ap_net_close(server->listen_fd);
    /* The accept thread is gone, so the table no longer changes under us. */
    for (int i = 0; i < AP_MAX_SESSIONS; i++) {
        struct ap_session *s = server->sessions[i];
        if (!s)
            continue;
        ap_session_kill(s, "receiver stopping");
        pthread_mutex_lock(&server->lock);
        server->sessions[i] = NULL;
        pthread_mutex_unlock(&server->lock);
        ap_session_join(s);
    }
    ap_srp_ahead_free(server);
    LOGI(TAG, "AirPlay receiver stopped");
    pthread_mutex_destroy(&server->lock);
    pthread_mutex_destroy(&server->pair_lock);
    pthread_mutex_destroy(&server->back_lock);
    free_config(&server->cfg);
    free(server);
}

int airplay_port(const struct airplay_server *server)
{
    return server->port;
}

const char *airplay_public_key_hex(const struct airplay_server *server)
{
    return server->public_key_hex;
}

const char *airplay_device_id(const struct airplay_server *server)
{
    return server->device_id;
}

const char *airplay_source_version(const struct airplay_server *server)
{
    return server->cfg.source_version;
}

const char *airplay_pairing_id(const struct airplay_server *server)
{
    return server->pairing_id;
}

uint64_t airplay_features(const struct airplay_server *server)
{
    return ap_info_features(&server->cfg);
}

/* ---- input ---- */

/* The session that should receive input: the one that got RECORD, else any
 * live one. Caller holds the server lock. */
static struct ap_session *current_session(struct airplay_server *server)
{
    if (server->active && !atomic_load(&server->active->closed))
        return server->active;
    for (int i = 0; i < AP_MAX_SESSIONS; i++)
        if (server->sessions[i] && !atomic_load(&server->sessions[i]->closed))
            return server->sessions[i];
    return NULL;
}

static int send_hid(struct airplay_server *server, int uid, const uint8_t *report, size_t len)
{
    struct ap_session *s = current_session(server);
    return s && ap_session_hid_report(s, uid, report, len) == 0 ? 0 : -1;
}

static int send_command(struct airplay_server *server, struct ap_pl *command)
{
    struct ap_session *s = current_session(server);
    if (!s) {
        ap_pl_free(command);
        return -1;
    }
    return ap_session_command(s, command) == 0 ? 0 : -1;
}

int airplay_touch(struct airplay_server *server, int finger, int x, int y, bool down)
{
    uint8_t report[12];
    if (finger < 0 || finger > 1)
        return -1;
    pthread_mutex_lock(&server->lock);
    server->touch[finger].down = down;
    server->touch[finger].x = x;
    server->touch[finger].y = y;
    ap_hid_touch_report(report, server);
    int rc = send_hid(server, AP_HID_TOUCH, report, sizeof(report));
    if (!down) {
        /* A lifted finger reports its last position once, then an empty slot. */
        server->touch[finger].x = 0;
        server->touch[finger].y = 0;
    }
    pthread_mutex_unlock(&server->lock);
    return rc;
}

static int8_t clamp_axis(int v)
{
    return (int8_t)(v < -127 ? -127 : v > 127 ? 127 : v);
}

/* Caller holds the server lock. */
static int send_knob(struct airplay_server *server, int wheel)
{
    struct ap_session *s = current_session(server);
    bool tilted = s && s->id == server->tilt_session;
    int x = tilted ? server->tilt_x : 0, y = tilted ? server->tilt_y : 0;
    uint8_t buttons = (uint8_t)((server->knob_select ? 1 : 0) | (server->knob_home ? 2 : 0) |
                                (server->knob_back ? 4 : 0));
    uint8_t report[4] = {buttons, (uint8_t)clamp_axis(x), (uint8_t)clamp_axis(y), (uint8_t)clamp_axis(wheel)};
    return send_hid(server, AP_HID_KNOB, report, sizeof(report));
}

int airplay_knob(struct airplay_server *server, int wheel)
{
    pthread_mutex_lock(&server->lock);
    int rc = send_knob(server, wheel);
    if (rc == 0)
        rc = send_knob(server, 0);
    pthread_mutex_unlock(&server->lock);
    return rc;
}

int airplay_tilt(struct airplay_server *server, int x, int y)
{
    pthread_mutex_lock(&server->lock);
    struct ap_session *s = current_session(server);
    int id = s ? s->id : 0, rc = 0;
    bool same = (x || y) && id && id == server->tilt_session && x == server->tilt_x &&
                y == server->tilt_y;
    if (!same) {
        server->tilt_x = x;
        server->tilt_y = y;
        server->tilt_session = id;
        rc = send_knob(server, 0);
        if (rc != 0)
            server->tilt_x = server->tilt_y = 0; /* not told: nothing is held */
    }
    pthread_mutex_unlock(&server->lock);
    LOGI(TAG, "tilt x=%d y=%d %s (session %d)", x, y,
         same ? "unchanged" : rc == 0 ? "sent" : "NOT SENT", id);
    return rc;
}

int airplay_button(struct airplay_server *server, enum airplay_button button, bool down)
{
    int rc = -1;
    uint8_t index = 0;
    pthread_mutex_lock(&server->lock);
    switch (button) {
    case AIRPLAY_BUTTON_SELECT:
        server->knob_select = down;
        rc = send_knob(server, 0);
        break;
    case AIRPLAY_BUTTON_HOME:
        server->knob_home = down;
        rc = send_knob(server, 0);
        break;
    case AIRPLAY_BUTTON_BACK:
        server->knob_back = down;
        rc = send_knob(server, 0);
        break;
    /* Selector values index the usage lists in the media and telephony
     * descriptors; 0 means nothing pressed. */
    case AIRPLAY_BUTTON_PLAY:
    case AIRPLAY_BUTTON_PAUSE:
    case AIRPLAY_BUTTON_PLAY_PAUSE:
    case AIRPLAY_BUTTON_NEXT:
    case AIRPLAY_BUTTON_PREVIOUS:
        index = down ? (uint8_t)(1 + (button - AIRPLAY_BUTTON_PLAY)) : 0;
        rc = send_hid(server, AP_HID_MEDIA, &index, 1);
        break;
    case AIRPLAY_BUTTON_CALL_ACCEPT:
    case AIRPLAY_BUTTON_CALL_END:
    case AIRPLAY_BUTTON_MUTE:
        index = !down ? 0 : button == AIRPLAY_BUTTON_CALL_ACCEPT ? 1
                          : button == AIRPLAY_BUTTON_CALL_END    ? 3
                                                                 : 4;
        rc = send_hid(server, AP_HID_TELEPHONY, &index, 1);
        break;
    case AIRPLAY_BUTTON_SIRI: {
        struct ap_pl *command = ap_pl_dict(), *params = ap_pl_dict();
        ap_pl_set(params, "siriAction", ap_pl_uint(down ? 2 : 3));
        ap_pl_set(command, "type", ap_pl_str("requestSiri"));
        ap_pl_set(command, "params", params);
        rc = send_command(server, command);
        break;
    }
    }
    pthread_mutex_unlock(&server->lock);
    return rc;
}

int airplay_force_key_frame(struct airplay_server *server)
{
    struct ap_pl *command = ap_pl_dict();
    ap_pl_set(command, "type", ap_pl_str("forceKeyFrame"));
    pthread_mutex_lock(&server->lock);
    int rc = send_command(server, command);
    pthread_mutex_unlock(&server->lock);
    return rc;
}

int airplay_request_ui(struct airplay_server *server, const char *url)
{
    struct ap_pl *command = ap_pl_dict();
    ap_pl_set(command, "type", ap_pl_str("requestUI"));
    if (url && *url) {
        struct ap_pl *params = ap_pl_dict();
        ap_pl_set(params, "url", ap_pl_str(url));
        ap_pl_set(command, "params", params);
    }
    pthread_mutex_lock(&server->lock);
    int rc = send_command(server, command);
    pthread_mutex_unlock(&server->lock);
    return rc;
}

/* AirPlaySession.showClusterUrl: showUI, then a key frame so the new view
 * appears at once. */
int airplay_cluster_show(struct airplay_server *server, const char *url)
{
    static const char *const types[] = {"showUI", "forceKeyFrame"};
    int rc = 0;
    pthread_mutex_lock(&server->lock);
    for (int i = 0; i < 2 && rc == 0; i++) {
        struct ap_pl *command = ap_pl_dict(), *params = ap_pl_dict();
        ap_pl_set(params, "uuid", ap_pl_str(AP_ALT_UUID));
        if (i == 0)
            ap_pl_set(params, "url", ap_pl_str(url));
        ap_pl_set(command, "type", ap_pl_str(types[i]));
        ap_pl_set(command, "params", params);
        rc = send_command(server, command);
    }
    pthread_mutex_unlock(&server->lock);
    return rc;
}

/* AirPlayInfoPlist.viewAreaCommand. */
int airplay_view_area(struct airplay_server *server, int index)
{
    int count = server->cfg.view_area_count;
    if (index < 0 || index >= count)
        return -1;
    struct ap_pl *command = ap_pl_dict(), *params = ap_pl_dict(), *adjacent = ap_pl_array();
    for (int i = 0; i < count; i++)
        if (i != index)
            ap_pl_append(adjacent, ap_pl_uint((uint64_t)i));
    ap_pl_set(params, "uuid", ap_pl_str(AP_MAIN_UUID));
    ap_pl_set(params, "viewAreaIndex", ap_pl_uint((uint64_t)index));
    ap_pl_set(params, "animationDurationMillis", ap_pl_uint(300));
    ap_pl_set(params, "adjacentViewAreas", adjacent);
    ap_pl_set(command, "type", ap_pl_str("updateViewArea"));
    ap_pl_set(command, "params", params);
    pthread_mutex_lock(&server->lock);
    int rc = send_command(server, command);
    pthread_mutex_unlock(&server->lock);
    return rc;
}

int airplay_set_night_mode(struct airplay_server *server, bool night)
{
    struct ap_pl *command = ap_pl_dict(), *params = ap_pl_dict();
    ap_pl_set(params, "nightMode", ap_pl_bool(night));
    ap_pl_set(command, "type", ap_pl_str("setNightMode"));
    ap_pl_set(command, "params", params);
    /* Stored first so a session whose event channel comes up later sends it. */
    atomic_store(&server->night_mode, night ? 1 : 0);
    pthread_mutex_lock(&server->lock);
    int rc = send_command(server, command);
    pthread_mutex_unlock(&server->lock);
    return rc;
}

/* changeModes values (Apple's AirPlayCommon.h, CarPlay spec tables 23-53..23-55). */
#define TRANSFER_TAKE 1
#define TRANSFER_UNTAKE 2
#define PRIORITY_USER_INITIATED 500
#define CONSTRAINT_ANYTIME 100
#define CONSTRAINT_USER_INITIATED 500

/* changeModes for Main Screen. A take marks the screen taken (the session's idle checks then expect no screen
 * traffic) and asked, with its holder unknown until the phone's modesChanged; an untake clears both.
 * constraint: the take and borrow constraints of a Take. */
static int change_screen(struct airplay_server *server, bool take, int constraint, const char *reason)
{
    struct ap_pl *command = ap_pl_dict(), *params = ap_pl_dict();
    struct ap_pl *resources = ap_pl_array(), *res = ap_pl_dict();
    ap_pl_set(res, "resourceID", ap_pl_uint(1)); /* Main Screen */
    ap_pl_set(res, "transferType", ap_pl_uint(take ? TRANSFER_TAKE : TRANSFER_UNTAKE));
    if (take) {
        ap_pl_set(res, "transferPriority", ap_pl_uint(PRIORITY_USER_INITIATED));
        ap_pl_set(res, "takeConstraint", ap_pl_uint((uint64_t)constraint));
        ap_pl_set(res, "borrowConstraint", ap_pl_uint((uint64_t)constraint));
    }
    ap_pl_append(resources, res);
    ap_pl_set(params, "resources", resources);
    if (reason && *reason)
        ap_pl_set(params, "reasonStr", ap_pl_str(reason));
    ap_pl_set(command, "type", ap_pl_str("changeModes"));
    ap_pl_set(command, "params", params);

    pthread_mutex_lock(&server->lock);
    struct ap_session *s = current_session(server);
    int rc = -1;
    if (s) {
        bool was = atomic_load(&s->screen_taken) != 0;
        bool asked = atomic_load(&s->screen_asked) != 0;
        int owner = atomic_load(&s->screen_owner);
        atomic_store(&s->screen_taken, take);
        atomic_store(&s->screen_asked, take);
        if (take)
            atomic_store(&s->screen_owner, AP_SCREEN_OWNER_UNKNOWN);   /* until the phone answers this Take */
        rc = ap_session_command(s, command) == 0 ? 0 : -1;
        if (rc != 0) {
            atomic_store(&s->screen_taken, was);
            atomic_store(&s->screen_asked, asked);
            atomic_store(&s->screen_owner, owner);
        }
    } else {
        ap_pl_free(command);
    }
    pthread_mutex_unlock(&server->lock);
    LOGI(TAG, "changeModes Main Screen %s (%s): rc=%d", take ? "Take" : "Untake", reason ? reason : "-", rc);
    return rc;
}

int airplay_take_screen(struct airplay_server *server, bool take, const char *reason)
{
    return change_screen(server, take, CONSTRAINT_USER_INITIATED, reason);
}

/* ---- giving Main Screen back after screen mirroring ---- */

/* Car tests: the phone sets CarPlay's screen up again (SETUP 110) only when asked late enough after mirroring ended.
 * Asked at once (Untake + requestUI, or Take, Untake, requestUI): its modesChanged "screen: controller" but no SETUP
 * 110, 6 times of 6; a requestUI 1.7 s after: none. Take, Untake and requestUI with the Untake ~2.8 s after: SETUP
 * 110 within 0.1 s of it, 6 times of 6. So it is the time, not the Take: the first attempt waits BACK_DELAY_MS, the
 * second is the fallback. */
#define BACK_DELAY_MS 2500 /* from mirroring's end to the first Take; its Untake goes BACK_HOLD_MS later */
#define BACK_ATTEMPTS 2
#define BACK_DIRECT_WAIT_MS 800 /* for SETUP 110 after a direct Untake + requestUI */
#define BACK_CLOSE_WAIT_MS 350  /* wait for an in-flight TEARDOWN if stream 110 is still open while taken */
static const int k_back_wait_ms[BACK_ATTEMPTS] = {2000, 2000}; /* for SETUP 110 after each fallback attempt */

#define BACK_POLL_MS 20
#define BACK_HOLD_MS 300 /* between the Take and the Untake: time for the phone's modesChanged */

static uint64_t back_ms_since(uint64_t t0)
{
    return (ap_monotonic_ns() - t0) / 1000000ull;
}

static bool back_stopped(struct airplay_server *server)
{
    return atomic_load(&server->back_cancel) || atomic_load(&server->stopping);
}

/* Waits up to ms. 1: a main screen stream was set up since base; 0: not; -1: stopped or no CarPlay session (a
 * stream set up in a session that has since ended brought nothing back). */
static int back_wait(struct airplay_server *server, int base, int ms)
{
    for (int waited = 0;; waited += BACK_POLL_MS) {
        if (back_stopped(server))
            return -1;
        pthread_mutex_lock(&server->lock);
        bool live = current_session(server) != NULL;
        pthread_mutex_unlock(&server->lock);
        if (!live)
            return -1;
        if (atomic_load(&server->screen_setups) != base)
            return 1;
        if (waited >= ms)
            return 0;
        struct timespec ts = {0, BACK_POLL_MS * 1000000L};
        nanosleep(&ts, NULL);
    }
}

/* Waits up to ms for an in-flight TEARDOWN/EOF to close stream 110 while screen_taken stays true (so a peer EOF
 * on the old stream never kills the session). 1: stream closed; 0: still open; -1: stopped or no session. */
static int back_wait_close(struct airplay_server *server, int ms)
{
    for (int waited = 0;; waited += BACK_POLL_MS) {
        if (back_stopped(server))
            return -1;
        pthread_mutex_lock(&server->lock);
        struct ap_session *s = current_session(server);
        bool live = s != NULL;
        bool open = s && atomic_load(&s->screen_open);
        pthread_mutex_unlock(&server->lock);
        if (!live)
            return -1;
        if (!open)
            return 1;
        if (waited >= ms)
            return 0;
        struct timespec ts = {0, BACK_POLL_MS * 1000000L};
        nanosleep(&ts, NULL);
    }
}

/* Each attempt counts only a SETUP 110 after its own Untake (*base, read just before it): one that comes before is
 * the late answer to an earlier ask, which the phone closes again once it sees the Take in between. */

/* Direct Untake + requestUI (when Main Screen was taken for a hidden display, without mirroring). */
static int back_direct_attempt(struct airplay_server *server, const char *reason, int *base)
{
    *base = atomic_load(&server->screen_setups);
    int rc = change_screen(server, false, 0, reason);
    return rc | airplay_request_ui(server, NULL);
}

/* Take, Untake, requestUI. */
static int back_attempt(struct airplay_server *server, const char *reason, int *base)
{
    *base = atomic_load(&server->screen_setups);
    if (change_screen(server, true, CONSTRAINT_ANYTIME, reason) != 0)
        return -1;
    struct timespec ts = {0, BACK_HOLD_MS * 1000000L};
    nanosleep(&ts, NULL);
    *base = atomic_load(&server->screen_setups);
    int rc = change_screen(server, false, 0, reason);
    return rc | airplay_request_ui(server, NULL);
}

static void back_run(struct airplay_server *server)
{
    uint64_t t0 = ap_monotonic_ns();
    int base = atomic_load(&server->screen_setups);
    int delay_ms = server->back_start_delay_ms;
    bool direct_first = server->back_direct_first;
    bool wait_close = server->back_wait_close;
    const char *reason = direct_first ? "Display visible" : "Screen mirroring ended";

    if (wait_close) {
        int close_ms = server->back_close_ms > 0 ? server->back_close_ms : BACK_CLOSE_WAIT_MS;
        int closed = back_wait_close(server, close_ms);
        if (closed < 0) {
            LOGI(TAG, "screen back: stopped at +%llu ms while waiting for stream 110 close: %s",
                 (unsigned long long)back_ms_since(t0),
                 back_stopped(server) ? "cancelled" : "no CarPlay session any more");
            return;
        }
        if (closed == 0) {
            int rc = back_direct_attempt(server, reason, &base);
            (void)airplay_force_key_frame(server);
            LOGI(TAG, "screen back: stream 110 stayed open after %llu ms while taken; sent untake, requestUI and "
                      "forceKeyFrame (rc %d)", (unsigned long long)back_ms_since(t0), rc);
            return;
        }
        LOGI(TAG, "screen back: in-flight stream 110 close finished at +%llu ms; asking it back",
             (unsigned long long)back_ms_since(t0));
    }

    if (delay_ms > 0) {
        int early = back_wait(server, base, delay_ms);
        if (early > 0) {
            LOGI(TAG, "screen back: SETUP 110 at +%llu ms, before any attempt: CarPlay's screen is back",
                 (unsigned long long)back_ms_since(t0));
            return;
        }
        if (early < 0) {
            LOGI(TAG, "screen back: stopped at +%llu ms before the first attempt: %s",
                 (unsigned long long)back_ms_since(t0),
                 back_stopped(server) ? "cancelled" : "no CarPlay session any more");
            return;
        }
    }

    int total = BACK_ATTEMPTS + (direct_first ? 1 : 0);
    int attempt = 0;
    if (direct_first && !back_stopped(server)) {
        attempt++;
        uint64_t ts = back_ms_since(t0);
        int rc = back_direct_attempt(server, reason, &base);
        int wait_ms = server->back_wait_ms > 0 ? server->back_wait_ms : BACK_DIRECT_WAIT_MS;
        LOGI(TAG, "screen back: attempt %d/%d (untake, requestUI) sent at +%llu ms (rc %d); waiting %d ms for "
                  "SETUP 110", attempt, total, (unsigned long long)ts, rc, wait_ms);
        int got = back_wait(server, base, wait_ms);
        if (got > 0) {
            LOGI(TAG, "screen back: SETUP 110 at +%llu ms, %llu ms after attempt %d: CarPlay's screen is back",
                 (unsigned long long)back_ms_since(t0), (unsigned long long)(back_ms_since(t0) - ts), attempt);
            return;
        }
        if (got < 0) {
            LOGI(TAG, "screen back: stopped at +%llu ms in attempt %d: %s", (unsigned long long)back_ms_since(t0),
                 attempt, back_stopped(server) ? "cancelled" : "no CarPlay session any more");
            return;
        }
        LOGI(TAG, "screen back: no SETUP 110 after attempt %d", attempt);
    }

    for (int n = 0; n < BACK_ATTEMPTS && !back_stopped(server); n++) {
        attempt++;
        uint64_t ts = back_ms_since(t0);
        int rc = back_attempt(server, reason, &base);
        int wait_ms = server->back_wait_ms > 0 ? server->back_wait_ms : k_back_wait_ms[n];
        LOGI(TAG, "screen back: attempt %d/%d (take, untake, requestUI) sent at +%llu ms (rc %d); waiting %d ms for "
                  "SETUP 110", attempt, total, (unsigned long long)ts, rc, wait_ms);
        int got = back_wait(server, base, wait_ms);
        if (got > 0) {
            LOGI(TAG, "screen back: SETUP 110 at +%llu ms, %llu ms after attempt %d: CarPlay's screen is back",
                 (unsigned long long)back_ms_since(t0), (unsigned long long)(back_ms_since(t0) - ts), attempt);
            return;
        }
        if (got < 0) {
            LOGI(TAG, "screen back: stopped at +%llu ms in attempt %d: %s", (unsigned long long)back_ms_since(t0),
                 attempt, back_stopped(server) ? "cancelled" : "no CarPlay session any more");
            return;
        }
        LOGI(TAG, "screen back: no SETUP 110 after attempt %d", attempt);
    }
    if (!back_stopped(server))
        LOGW(TAG, "[airplay.screen_back.failed] no SETUP 110 after %llu ms, %d attempts: "
                  "CarPlay has no picture until its session starts again",
             (unsigned long long)back_ms_since(t0), total);
}

static void *back_main(void *arg)
{
    struct airplay_server *server = arg;
    back_run(server);
    atomic_store(&server->back_running, false);   /* back, failed or stopped: airplay_screen_back_running */
    return NULL;
}

int airplay_screen_back_running(struct airplay_server *server)
{
    return server && atomic_load(&server->back_running) ? 1 : 0;
}

void airplay_screen_back_cancel(struct airplay_server *server)
{
    if (!server)
        return;
    pthread_mutex_lock(&server->back_lock);
    if (server->back_started) {
        atomic_store(&server->back_cancel, true);
        pthread_join(server->back_thread, NULL);
        server->back_started = false;
    }
    atomic_store(&server->back_cancel, false);
    pthread_mutex_unlock(&server->back_lock);
}

static int screen_back_start(struct airplay_server *server, int delay_ms, bool direct_first)
{
    if (!server)
        return -1;
    airplay_screen_back_cancel(server);
    bool open = false, taken = false;
    pthread_mutex_lock(&server->lock);
    struct ap_session *s = current_session(server);
    if (s) {
        open = atomic_load(&s->screen_open) != 0;
        taken = atomic_load(&s->screen_taken) != 0;
    }
    pthread_mutex_unlock(&server->lock);
    if (open && !(direct_first && taken)) {
        LOGI(TAG, "screen back: CarPlay's main screen stream is open: nothing to do");
        return 1;
    }
    pthread_mutex_lock(&server->back_lock);
    server->back_start_delay_ms = delay_ms >= 0 ? delay_ms
                                  : (server->back_delay_ms > 0 ? server->back_delay_ms : BACK_DELAY_MS);
    server->back_direct_first = direct_first;
    server->back_wait_close = open && taken;
    atomic_store(&server->back_running, true);
    int rc = pthread_create(&server->back_thread, NULL, back_main, server) == 0 ? 0 : -1;
    server->back_started = rc == 0;
    if (rc != 0)
        atomic_store(&server->back_running, false);
    pthread_mutex_unlock(&server->back_lock);
    if (rc != 0)
        LOGE(TAG, "[airplay.screen_back.thread] the screen back thread did not start: Main Screen not given back");
    return rc;
}

int airplay_screen_back(struct airplay_server *server)
{
    return screen_back_start(server, -1, false);
}

int airplay_screen_return(struct airplay_server *server, int delay_ms)
{
    return screen_back_start(server, delay_ms, true);
}

int airplay_screen_active(struct airplay_server *server)
{
    int active = 0;
    pthread_mutex_lock(&server->lock);
    struct ap_session *s = current_session(server);
    if (s && atomic_load(&s->screen_open))
        active = 1;
    pthread_mutex_unlock(&server->lock);
    return active;
}

int airplay_mic_send(struct airplay_server *server, const uint8_t *payload, size_t len,
                     int samples)
{
    int rc = -1;
    pthread_mutex_lock(&server->lock);
    struct ap_session *s = current_session(server);
    for (int i = 0; s && i < AP_MAX_AUDIO && rc != 0; i++)
        if (s->audio[i])
            rc = ap_audio_mic_send(s->audio[i], payload, len, samples);
    pthread_mutex_unlock(&server->lock);
    return rc;
}
