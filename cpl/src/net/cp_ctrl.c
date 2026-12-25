/* The request that makes the phone open AirPlay over Wi-Fi: cp_ctrl.h. */
#include "cp_ctrl.h"

#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

/* No lwip/sockets.h: pthread.h has an iovec of its own on QNX. */
#include "lwip/ip6_addr.h"

#include "airplay/ap_net.h"
#include "cp_log.h"
#include "cic/cpl_messages.h"

#define TAG "cp-ctrl"

#define TICK_MS 200
#define BROWSE_FIRST_MS 1000u   /* the question again after this, then twice as long each time */
#define BROWSE_MAX_MS 8000u
#define ASK_AGAIN_MS 5000u      /* it answered but has not connected */
#define ASK_RETRY_MS 1500u      /* it did not answer */
#define ASK_MAX 12
#define CONNECT_TIMEOUT_MS 2000
#define ANSWER_TIMEOUT_MS 4000
#define CP_CTRL_UNPUBLISHED 6   /* questions (about 23 s after the join) before cfg.unpublished */

struct cp_ctrl {
    struct cp_ctrl_cfg cfg;
    pthread_t thread;
    volatile int stop;
    pthread_mutex_t lock;
    unsigned joins;                 /* one up for each time the phone joined */
    int here;
    struct cp_mdns_ctrl ep[2];      /* IPv4, IPv6; port 0 = not found */
};

static uint64_t mono_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000ull + (uint64_t)ts.tv_nsec / 1000000ull;
}

static void addr_text(const struct cp_mdns_ctrl *e, char *out, size_t cap)
{
    const uint8_t *b = e->addr;
    if (e->is_v6) {
        ip6_addr_t a;
        char host[48];
        memset(&a, 0, sizeof(a));
        memcpy(a.addr, b, 16);
        ip6addr_ntoa_r(&a, host, sizeof(host));
        snprintf(out, cap, "[%s]:%u", host, (unsigned)e->port);
    } else {
        snprintf(out, cap, "%u.%u.%u.%u:%u", b[0], b[1], b[2], b[3], (unsigned)e->port);
    }
}

size_t cp_ctrl_build_request(const struct cp_mdns_ctrl *to, const char *device_id, const char *source_version,
                             char *out, size_t out_cap)
{
    unsigned m[6];
    unsigned long long id = 0;
    char host[64];
    int n;
    if (!device_id || sscanf(device_id, "%2x:%2x:%2x:%2x:%2x:%2x", &m[0], &m[1], &m[2], &m[3], &m[4], &m[5]) != 6)
        return 0;
    for (int i = 0; i < 6; i++)
        id = id << 8 | m[i];
    addr_text(to, host, sizeof(host));
    n = snprintf(out, out_cap,
                 "GET /ctrl-int/1/connect HTTP/1.1\r\nHost: %s\r\nUser-Agent: AirPlay/%s\r\n"
                 "AirPlay-Receiver-Device-ID: %llu\r\nConnection: close\r\n\r\n",
                 host, source_version ? source_version : "", id);
    return n > 0 && (size_t)n < out_cap ? (size_t)n : 0;
}

/* The status code of the phone's answer, or 0. */
static int ask(struct cp_ctrl *c, const struct cp_mdns_ctrl *e)
{
    char req[320], ans[256];
    int code = 0, fd;
    uint64_t end;
    size_t got = 0, n = cp_ctrl_build_request(e, c->cfg.device_id, c->cfg.source_version, req, sizeof(req));
    if (!n) {
        LOGE(TAG, "no request: device id %s", c->cfg.device_id ? "malformed" : "missing");
        return 0;
    }
    fd = ap_net_tcp_connect(e->addr, e->is_v6, e->port, CONNECT_TIMEOUT_MS);
    if (fd < 0) {
        LOGW(TAG, "asked the iPhone to connect (IPv%d port %u): no connection", e->is_v6 ? 6 : 4, (unsigned)e->port);
        return 0;
    }
    ans[0] = '\0';
    end = mono_ms() + ANSWER_TIMEOUT_MS;
    if (ap_net_send_all(fd, req, n) == 0) {
        while (!c->stop && got < sizeof(ans) - 1 && !strstr(ans, "\r\n") && mono_ms() < end) {
            int r = ap_net_recv(fd, ans + got, sizeof(ans) - 1 - got, TICK_MS);
            if (r == AP_NET_CLOSED)
                break;
            got += (size_t)r;           /* AP_NET_TIMEOUT is 0 */
            ans[got] = '\0';
        }
    }
    ap_net_close(fd);
    if (sscanf(ans, "HTTP/%*d.%*d %d", &code) == 1)
        LOGI(TAG, "asked the iPhone to connect (IPv%d port %u): HTTP %d", e->is_v6 ? 6 : 4, (unsigned)e->port, code);
    else
        LOGW(TAG, "asked the iPhone to connect (IPv%d port %u): connected, not answered", e->is_v6 ? 6 : 4,
             (unsigned)e->port);
    return code;
}

static void progress(struct cp_ctrl *c, const char *text)
{
    if (c->cfg.on_progress)
        c->cfg.on_progress(c->cfg.user, text);
}

static void *ctrl_main(void *arg)
{
    struct cp_ctrl *c = arg;
    unsigned join = 0, asks = 0, fam = 0, browses = 0;
    int done = 1, addressed = 0;
    uint64_t next_browse = 0, next_ask = 0, browse_every = 0;

    while (!c->stop) {
        struct cp_mdns_ctrl ep[2];
        unsigned joins;
        int here;
        uint64_t now;
        struct timespec ts = {0, TICK_MS * 1000000L};
        nanosleep(&ts, NULL);
        pthread_mutex_lock(&c->lock);
        joins = c->joins;
        here = c->here;
        memcpy(ep, c->ep, sizeof(ep));
        pthread_mutex_unlock(&c->lock);
        now = mono_ms();
        if (joins != join) {
            join = joins;
            done = addressed = 0;
            asks = browses = 0;
            next_browse = next_ask = now;
            browse_every = BROWSE_FIRST_MS;
        }
        if (done || !here)
            continue;
        if (c->cfg.came && c->cfg.came(c->cfg.user)) {
            LOGI(TAG, "the iPhone is on AirPlay (asked %u times)", asks);
            done = 1;                   /* until it joins again: one that leaves is not called back */
            continue;
        }
        if (!addressed && c->cfg.has_address && c->cfg.has_address(c->cfg.user)) {
            addressed = 1;
            progress(c, CPL_MSG_WL_HAS_ADDRESS);
        }
        if (!ep[0].port && !ep[1].port) {
            if (now >= next_browse) {
                next_browse = now + browse_every;
                browse_every = browse_every * 2 > BROWSE_MAX_MS ? BROWSE_MAX_MS : browse_every * 2;
                if (++browses == CP_CTRL_UNPUBLISHED) {
                    LOGW(TAG, "the iPhone does not publish _carplay-ctrl._tcp (asked %u times, address %s)", browses,
                         addressed ? "given" : "not given");
                    if (c->cfg.unpublished)
                        c->cfg.unpublished(c->cfg.user);
                }
                c->cfg.browse(c->cfg.user);
            }
            continue;
        }
        if (now < next_ask)
            continue;
        if (asks >= ASK_MAX) {
            LOGE(TAG, "the iPhone did not connect to AirPlay after %u requests", asks);
            progress(c, CPL_MSG_WL_NOT_STARTED);
            done = 1;
            continue;
        }
        if (!ep[fam].port)
            fam ^= 1u;
        if (asks++ == 0)
            progress(c, CPL_MSG_WL_ASKING);
        int ok = ask(c, &ep[fam]) / 100 == 2;
        next_ask = mono_ms() + (ok ? ASK_AGAIN_MS : ASK_RETRY_MS);
        fam ^= 1u;                      /* the other address, if it has one, next time */
    }
    return NULL;
}

struct cp_ctrl *cp_ctrl_start(const struct cp_ctrl_cfg *cfg)
{
    struct cp_ctrl *c = calloc(1, sizeof(*c));
    if (!c)
        return NULL;
    c->cfg = *cfg;
    pthread_mutex_init(&c->lock, NULL);
    if (pthread_create(&c->thread, NULL, ctrl_main, c) != 0) {
        pthread_mutex_destroy(&c->lock);
        free(c);
        return NULL;
    }
    return c;
}

void cp_ctrl_stop(struct cp_ctrl *c)
{
    if (!c)
        return;
    c->stop = 1;
    pthread_join(c->thread, NULL);
    pthread_mutex_destroy(&c->lock);
    free(c);
}

void cp_ctrl_joined(struct cp_ctrl *c)
{
    if (!c)
        return;
    pthread_mutex_lock(&c->lock);
    c->joins++;
    c->here = 1;
    memset(c->ep, 0, sizeof(c->ep));
    pthread_mutex_unlock(&c->lock);
}

void cp_ctrl_left(struct cp_ctrl *c)
{
    if (!c)
        return;
    pthread_mutex_lock(&c->lock);
    c->here = 0;
    pthread_mutex_unlock(&c->lock);
}

void cp_ctrl_found(struct cp_ctrl *c, const struct cp_mdns_ctrl *ctrl)
{
    struct cp_mdns_ctrl *e;
    int fresh;
    if (!c || !ctrl->port)
        return;
    pthread_mutex_lock(&c->lock);
    e = &c->ep[ctrl->is_v6 ? 1 : 0];
    fresh = e->port != ctrl->port || memcmp(e->addr, ctrl->addr, sizeof(e->addr)) != 0;
    *e = *ctrl;
    pthread_mutex_unlock(&c->lock);
    if (fresh)
        LOGI(TAG, "found the iPhone's _carplay-ctrl._tcp (IPv%d port %u)", ctrl->is_v6 ? 6 : 4, (unsigned)ctrl->port);
}
