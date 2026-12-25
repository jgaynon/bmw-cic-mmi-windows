/*
 * Wireless CarPlay transport controller: ties RTL8821CU WLAN SoftAP, lwIP
 * dual-stack Ethernet netif, DHCPv4, mDNS/Bonjour, and BR/EDR BT RFCOMM together.
 */
#include "cp_wireless.h"

#include <pthread.h>
#ifdef __QNXNTO__
#include <sched.h>
#endif
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <time.h>

#include "mbedtls/ctr_drbg.h"
#include "mbedtls/entropy.h"

#include "bt/bt_stack.h"
#include "cp_log.h"
#include "net/cp_ctrl.h"
#include "net/cp_dhcpd.h"
#include "net/cp_mdns.h"
#include "net/cp_net_eth.h"
#include "wireless/ap_mlme.h"
#include "wireless/ap_wpa2.h"
#include "wireless/rtl8821c.h"

#define TAG "wireless"

/* Above HmiMain's priority-12 UI threads (matching the DRA300 audio writer and cicaalive) and below
 * CicHighEceUsaRoot (14), so HMI popups and screen transitions cannot starve Wi-Fi RX/TX. */
#define WIRELESS_PRIO 13

static void wireless_raise_prio(const char *role)
{
#ifdef __QNXNTO__
    struct sched_param sp;
    int policy = -1, was, rc;
    memset(&sp, 0, sizeof(sp));
    pthread_getschedparam(pthread_self(), &policy, &sp);
    was = sp.sched_priority;
    if (was < WIRELESS_PRIO) {
        sp.sched_priority = WIRELESS_PRIO;
        rc = pthread_setschedparam(pthread_self(), SCHED_RR, &sp);
        pthread_getschedparam(pthread_self(), &policy, &sp);
        if (rc)
            LOGW(TAG, "wireless %s priority %d refused (rc %d): stays at %d (policy %d)",
                 role, WIRELESS_PRIO, rc, sp.sched_priority, policy);
        else
            LOGI(TAG, "wireless %s priority %d -> %d (policy %d)", role, was, sp.sched_priority, policy);
    }
#else
    (void)role;
#endif
}

#define TX_QUEUE_SLOTS 96
#define TX_FRAME_MAX 1600
#define RX_BATCH_SLOTS 32u
#define RX_BATCH_FRAME_MAX 1600u

struct tx_item {
    size_t len;
    uint8_t data[TX_FRAME_MAX];
};

struct rx_eth_batch {
    size_t count;
    const uint8_t *ptrs[RX_BATCH_SLOTS];
    size_t lens[RX_BATCH_SLOTS];
    uint8_t frames[RX_BATCH_SLOTS][RX_BATCH_FRAME_MAX];
};

/* The sender: every 802.11 frame ap_mlme makes is queued here and sent to the dongle by a dedicated thread that does
 * not hold rtl_lock, so a stalled bulk OUT cannot block the RX thread (which acquires rtl_lock per frame). */
#define SND_SLOTS 128 /* ~310 KB: what comes in a stuck send's 500 ms (usb_rtl8821cu_qnx.c OUT_TIMEOUT_MS) */
#define SND_FRAME_MAX 2400u /* rtl8821c_tx_frame's limit */
#define SND_SLOW_MS 50u     /* a send this long is counted and logged (normally under 1 ms) */
#define SND_STUCK_MS 150u   /* a send under way this long: the RX thread logs the chip's TX queues once */
/* TCP data from the phone: lwIP acknowledges every second segment at once, and the RX thread sends the ACK it only
 * marked once no bulk IN has come for this long (or the first such segment is this old), rather than after every frame,
 * which cost a bulk OUT per segment. The timer's 1 ms tick makes it 2-3 ms. */
#define ACK_QUIET_MS 2u

struct snd_item {
    struct rtl8821c_tx_meta m;
    size_t len;
    uint8_t frame[SND_FRAME_MAX];
};

struct snd_stats {
    unsigned sent, failed, dropped, slow, max_ms;
};

struct cp_wireless {
    struct cp_wireless_cfg cfg;
    struct rtl_usb *wlan_usb;
    struct bt_hci_usb *bt_usb;

    char ssid[33];
    char passphrase[32];
    uint8_t bssid[6];
    uint8_t channel;
    uint8_t bw_mhz;

    struct rtl8821c_dev rtl;
    struct ap_mlme mlme;
    pthread_mutex_t rtl_lock; /* serializes TX/MLME calls into rtl8821c */

    struct cp_net_eth *net;
    struct cp_dhcpd *dhcpd;
    struct cp_mdns *mdns;
    struct cp_ctrl *ctrl;
    struct bt_stack *bt;
    uint8_t shut_out[AP_SHUT_OUT_MAX][6]; /* as last given to mlme */
    int shut_out_n;

    /* Async TX queue off the lwIP core lock */
    struct tx_item *txq;
    unsigned tx_head, tx_count;
    int tx_stop;
    pthread_mutex_t tx_lock;
    pthread_cond_t tx_cond;
    pthread_t tx_thread;
    int tx_running;

    /* Sender of 802.11 frames, off rtl_lock */
    struct snd_item *sndq;
    unsigned snd_head, snd_count;
    int snd_stop;
    int snd_running;
    pthread_mutex_t snd_lock;
    pthread_cond_t snd_cond;
    pthread_t snd_thread;
    uint64_t snd_busy_since; /* when the send under way began; 0: none */
    int snd_busy_ep;
    unsigned snd_busy_qsel, snd_busy_len;
    int snd_busy_logged; /* its TX queue line is written */
    struct snd_stats snd;

    /* The start's two helpers: the keys (rng, PSK, PMK) and Bluetooth's firmware and setup, beside the Wi-Fi's. */
    pthread_t keys_thread, bt_thread;
    int keys_running, bt_starting;
    int keys_ok;
    uint8_t pmk[32];
    /* A phone paired since the passphrase was last made: the next cp_wireless_rotate_if_paired makes a new one. */
    pthread_mutex_t psk_lock;
    int psk_due;

    /* WLAN RX + watchdog thread */
    struct rx_eth_batch *rx_batch; /* used only by rx_thread_main to batch cp_net_eth_rx_batch calls */
    volatile int stop;
    volatile int rx_ended; /* the RX thread ended by itself: bulk IN failed (unplugged, or the dongle's USB failed) */
    pthread_t rx_thread;
    int rx_running;

    mbedtls_entropy_context entropy;
    mbedtls_ctr_drbg_context drbg;
    int rng_ready;
};

static uint64_t mono_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000ull + (uint64_t)ts.tv_nsec / 1000000ull;
}

/* Fill out[] with cryptographically secure random bytes from the seeded
 * CTR_DRBG. Returns 0 on success. If the DRBG is not ready or fails, returns -1
 * and fills nothing: key material (WPA2 passphrase, GTK, nonces) is NEVER
 * derived from a predictable source such as uptime. Every caller must fail
 * closed on -1 rather than start the AP with guessable keys. */
static int rng_fill(struct cp_wireless *w, uint8_t *out, size_t len)
{
    if (w->rng_ready && mbedtls_ctr_drbg_random(&w->drbg, out, len) == 0)
        return 0;
    cp_log(CP_LOG_ERROR, TAG, "secure RNG unavailable: refusing to generate key material");
    return -1;
}

/* A new passphrase: 16 letters and digits (no 0/O, 1/l/I). -1, and nothing written, when the secure RNG fails. */
static int make_psk(struct cp_wireless *w, char out[17])
{
    static const char alnum[] = "ABCDEFGHJKLMNPQRSTUVWXYZabcdefghijkmnopqrstuvwxyz23456789";
    uint8_t rnd[16];
    if (rng_fill(w, rnd, sizeof(rnd)) != 0)
        return -1;
    for (int i = 0; i < 16; i++)
        out[i] = alnum[rnd[i] % (sizeof(alnum) - 1u)];
    out[16] = '\0';
    memset(rnd, 0, sizeof(rnd));
    return 0;
}

/* Kept in <state_dir>/wifi_psk.txt, written beside it and renamed over it: a start never reads half of one. */
static void save_psk(const char *state_dir, const char *psk)
{
    char path[300], tmp[310];
    if (!state_dir || !state_dir[0])
        return;
    mkdir(state_dir, 0755);
    snprintf(path, sizeof(path), "%s/wifi_psk.txt", state_dir);
    snprintf(tmp, sizeof(tmp), "%s.new", path);
    FILE *f = fopen(tmp, "w");
    if (!f) {
        LOGW(TAG, "cannot write %s: the Wi-Fi password is not kept for the next start", tmp);
        return;
    }
    int bad = fprintf(f, "%s\n", psk) < 0;
    bad |= fclose(f) != 0;
    if (bad || rename(tmp, path) != 0) {
        LOGW(TAG, "cannot write %s: the Wi-Fi password is not kept for the next start", path);
        remove(tmp);
    }
}

static int load_or_make_psk(struct cp_wireless *w, const char *state_dir)
{
    char path[300];
    if (state_dir && state_dir[0]) {
        snprintf(path, sizeof(path), "%s/wifi_psk.txt", state_dir);
        FILE *f = fopen(path, "r");
        if (f) {
            char line[64];
            if (fgets(line, sizeof(line), f)) {
                size_t n = strcspn(line, "\r\n");
                if (n >= 8 && n < sizeof(w->passphrase)) {
                    memcpy(w->passphrase, line, n);
                    w->passphrase[n] = '\0';
                    fclose(f);
                    return 0;
                }
            }
            fclose(f);
        }
    }
    if (make_psk(w, w->passphrase) != 0) {
        w->passphrase[0] = '\0';
        return -1; /* fail closed: no secure RNG means no passphrase, so the AP will not start */
    }
    save_psk(state_dir, w->passphrase);
    return 0;
}

/* ---- ap_mlme callbacks ---- */

/* Queued for the sender thread; sent at once only while it does not run (the deauthentication at the stop). */
static int cb_tx_80211(void *user, const struct rtl8821c_tx_meta *m, const uint8_t *frame,
                       size_t len)
{
    struct cp_wireless *w = user;
    if (!w->snd_running)
        return rtl8821c_tx_frame(&w->rtl, m, frame, len);
    if (len == 0 || len > SND_FRAME_MAX)
        return -1;
    pthread_mutex_lock(&w->snd_lock);
    if (w->snd_stop || w->snd_count >= SND_SLOTS) {
        w->snd.dropped++;
        pthread_mutex_unlock(&w->snd_lock);
        return -1;
    }
    struct snd_item *it = &w->sndq[(w->snd_head + w->snd_count) % SND_SLOTS];
    it->m = *m;
    it->len = len;
    memcpy(it->frame, frame, len);
    w->snd_count++;
    pthread_cond_signal(&w->snd_cond);
    pthread_mutex_unlock(&w->snd_lock);
    return 0;
}

static int snd_ep(const struct cp_wireless *w, const struct rtl8821c_tx_meta *m)
{
    return (m->qsel < 20u) ? w->rtl.qsel_to_ep[m->qsel] : 0; /* as rtl8821c_tx_frame */
}

/* Sends the queued frames in order. The slot being sent stays counted, so cb_tx_80211 does not write it. */
static void *snd_thread_main(void *arg)
{
    struct cp_wireless *w = arg;
    unsigned logged = 0;
    wireless_raise_prio("snd");
    pthread_mutex_lock(&w->snd_lock);
    for (;;) {
        while (w->snd_count == 0 && !w->snd_stop)
            pthread_cond_wait(&w->snd_cond, &w->snd_lock);
        if (w->snd_stop) { /* what is left is dropped: the stop sends its deauthentication itself */
            w->snd.dropped += w->snd_count;
            w->snd_count = 0;
            break;
        }
        struct snd_item *it = &w->sndq[w->snd_head];
        uint64_t t0 = mono_ms();
        int ep = snd_ep(w, &it->m);
        w->snd_busy_since = t0 ? t0 : 1u;
        w->snd_busy_ep = ep;
        w->snd_busy_qsel = it->m.qsel;
        w->snd_busy_len = (unsigned)it->len;
        w->snd_busy_logged = 0;
        pthread_mutex_unlock(&w->snd_lock);

        int rc = rtl8821c_tx_frame(&w->rtl, &it->m, it->frame, it->len);
        unsigned ms = (unsigned)(mono_ms() - t0);
        unsigned qsel = it->m.qsel, len = (unsigned)it->len;

        pthread_mutex_lock(&w->snd_lock);
        w->snd_busy_since = 0;
        w->snd_head = (w->snd_head + 1u) % SND_SLOTS;
        w->snd_count--;
        if (rc == 0)
            w->snd.sent++;
        else
            w->snd.failed++;
        if (ms > w->snd.max_ms)
            w->snd.max_ms = ms;
        if (ms >= SND_SLOW_MS || rc != 0) {
            w->snd.slow += ms >= SND_SLOW_MS ? 1u : 0u;
            unsigned left = w->snd_count;
            pthread_mutex_unlock(&w->snd_lock);
            if (++logged <= 20u || logged % 100u == 0u)
                LOGW(TAG, "send to the dongle %s after %u ms: endpoint %d, queue %u, %u bytes; %u frames waiting "
                     "behind it (%u such sends so far)", rc == 0 ? "done" : "failed", ms, ep, qsel, len, left, logged);
            pthread_mutex_lock(&w->snd_lock);
        }
    }
    pthread_mutex_unlock(&w->snd_lock);
    return NULL;
}

/* From the RX thread: a send under way for SND_STUCK_MS gets one line of the chip's TX queues, read while it waits. */
static void snd_check_stuck(struct cp_wireless *w, uint64_t now)
{
    char why[128];
    int dump = 0;
    pthread_mutex_lock(&w->snd_lock);
    if (w->snd_busy_since && !w->snd_busy_logged && now - w->snd_busy_since >= SND_STUCK_MS) {
        w->snd_busy_logged = 1;
        dump = 1;
        snprintf(why, sizeof(why), "a send has waited %u ms: endpoint %d, queue %u, %u bytes, %u frames behind it",
                 (unsigned)(now - w->snd_busy_since), w->snd_busy_ep, w->snd_busy_qsel, w->snd_busy_len,
                 w->snd_count ? w->snd_count - 1u : 0u);
    }
    pthread_mutex_unlock(&w->snd_lock);
    if (dump) {
        pthread_mutex_lock(&w->rtl_lock);
        rtl8821c_log_tx_queues(&w->rtl, why);
        pthread_mutex_unlock(&w->rtl_lock);
    }
}

static int cb_cam_set(void *user, uint8_t cam_idx, uint8_t key_idx, int is_group,
                      const uint8_t addr[6], const uint8_t key[16])
{
    struct cp_wireless *w = user;
    return rtl8821c_cam_set_key(&w->rtl, cam_idx, key_idx, is_group, addr, key);
}

static int cb_cam_clr(void *user, uint8_t cam_idx)
{
    struct cp_wireless *w = user;
    return rtl8821c_cam_clear_key(&w->rtl, cam_idx);
}

static int cb_sta_ra(void *user, uint8_t mac_id, uint8_t bw_mhz, int vht_en, int sgi_en)
{
    struct cp_wireless *w = user;
    return rtl8821c_sta_ra_init(&w->rtl, mac_id, bw_mhz, vht_en, sgi_en);
}

static int cb_sta_media(void *user, uint8_t mac_id, int connected)
{
    struct cp_wireless *w = user;
    return rtl8821c_sta_media_status(&w->rtl, mac_id, connected);
}

static void rx_batch_flush(struct cp_wireless *w)
{
    struct rx_eth_batch *b = w->rx_batch;
    if (!b || b->count == 0)
        return;
    if (w->net)
        cp_net_eth_rx_batch(w->net, b->ptrs, b->lens, b->count);
    b->count = 0;
}

static uint8_t *cb_rx_eth_buf(void *user, size_t len)
{
    struct cp_wireless *w = user;
    struct rx_eth_batch *b = w->rx_batch;
    if (!b || len > RX_BATCH_FRAME_MAX)
        return NULL;
    if (b->count >= RX_BATCH_SLOTS)
        rx_batch_flush(w);
    return b->frames[b->count];
}

static void cb_rx_eth(void *user, const uint8_t *eth, size_t len)
{
    struct cp_wireless *w = user;
    struct rx_eth_batch *b = w->rx_batch;
    if (b && len <= RX_BATCH_FRAME_MAX) {
        if (b->count >= RX_BATCH_SLOTS)
            rx_batch_flush(w);
        uint8_t *dst = b->frames[b->count];
        if (eth != dst)
            memcpy(dst, eth, len);
        b->ptrs[b->count] = dst;
        b->lens[b->count] = len;
        b->count++;
        return;
    }
    if (w->net)
        cp_net_eth_rx(w->net, eth, len);
}

/* The TIM changed: the beacon page again (under rtl_lock: ap_mlme calls this from inside its TX and RX paths). */
static int cb_beacon_changed(void *user)
{
    struct cp_wireless *w = user;
    uint8_t bcn[320];
    uint8_t tim_off = 0;
    size_t blen = ap_mlme_build_beacon(&w->mlme, bcn, sizeof(bcn), &tim_off);
    if (blen == 0)
        return -1;
    return rtl8821c_update_beacon(&w->rtl, bcn, blen, tim_off);
}

static void cb_rand(void *user, uint8_t *out, size_t len)
{
    /* Callback type is void, so it cannot signal failure. Never leave the
     * buffer uninitialised (that would leak stack memory into a nonce); zero it
     * instead. In practice this path is unreachable once the AP is up, because
     * a failed RNG at start leaves keys_ok false and the AP never starts. */
    if (rng_fill((struct cp_wireless *)user, out, len) != 0)
        memset(out, 0, len);
}

static void cb_sta_authorized(void *user, const uint8_t sta_mac[6])
{
    struct cp_wireless *w = user;
    LOGI(TAG, "iPhone authorized on 5 GHz AP; announcing mDNS");
    if (w->mdns)
        cp_mdns_announce(w->mdns);
    cp_ctrl_joined(w->ctrl);
    if (w->cfg.on_sta_authorized)
        w->cfg.on_sta_authorized(w->cfg.user, sta_mac);
}

static void cb_sta_disconnected(void *user, const uint8_t sta_mac[6], int why)
{
    struct cp_wireless *w = user;
    cp_ctrl_left(w->ctrl);
    if (w->cfg.on_sta_disconnected)
        w->cfg.on_sta_disconnected(w->cfg.user, sta_mac, why);
}

/* ---- asking the phone to start CarPlay (net/cp_ctrl.h) ---- */

static void cb_ctrl_found(void *user, const struct cp_mdns_ctrl *ctrl)
{
    cp_ctrl_found(((struct cp_wireless *)user)->ctrl, ctrl);
}

static void cb_ctrl_browse(void *user) { cp_mdns_browse_ctrl(((struct cp_wireless *)user)->mdns); }

static int cb_has_address(void *user) { return cp_dhcpd_leased(((struct cp_wireless *)user)->dhcpd); }

static int cb_came(void *user)
{
    struct cp_wireless *w = user;
    return w->cfg.airplay_came ? w->cfg.airplay_came(w->cfg.user) : 0;
}

static void cb_ctrl_unpublished(void *user)
{
    struct cp_wireless *w = user;
    if (w->cfg.on_ctrl_unpublished)
        w->cfg.on_ctrl_unpublished(w->cfg.user);
}

static void cb_progress(void *user, const char *text)
{
    struct cp_wireless *w = user;
    if (w->cfg.on_progress)
        w->cfg.on_progress(w->cfg.user, text);
}

/* ---- lwIP TX queue -> writer thread ---- */

static int net_tx_cb(void *user, const uint8_t *frame, size_t len)
{
    struct cp_wireless *w = user;
    if (!w->txq || len > TX_FRAME_MAX)
        return -1;
    pthread_mutex_lock(&w->tx_lock);
    if (w->tx_stop || w->tx_count >= TX_QUEUE_SLOTS) {
        pthread_mutex_unlock(&w->tx_lock);
        return -1;
    }
    struct tx_item *slot = &w->txq[(w->tx_head + w->tx_count) % TX_QUEUE_SLOTS];
    memcpy(slot->data, frame, len);
    slot->len = len;
    w->tx_count++;
    pthread_cond_signal(&w->tx_cond);
    pthread_mutex_unlock(&w->tx_lock);
    return 0;
}

static void *tx_thread_main(void *arg)
{
    struct cp_wireless *w = arg;
    wireless_raise_prio("tx");
    pthread_mutex_lock(&w->tx_lock);
    for (;;) {
        while (w->tx_count == 0 && !w->tx_stop)
            pthread_cond_wait(&w->tx_cond, &w->tx_lock);
        if (w->tx_count == 0)
            break;
        /* Keep the slots counted while sending so net_tx_cb cannot overwrite them, avoiding a 1.6 KB struct copy per
         * frame; drain a short burst under one rtl_lock without starving the RX thread. */
        unsigned head = w->tx_head;
        unsigned n = w->tx_count > 16u ? 16u : w->tx_count;
        pthread_mutex_unlock(&w->tx_lock);

        pthread_mutex_lock(&w->rtl_lock);
        for (unsigned i = 0; i < n; i++) {
            const struct tx_item *slot = &w->txq[(head + i) % TX_QUEUE_SLOTS];
            (void)ap_mlme_tx_eth(&w->mlme, slot->data, slot->len);
        }
        pthread_mutex_unlock(&w->rtl_lock);

        pthread_mutex_lock(&w->tx_lock);
        w->tx_head = (head + n) % TX_QUEUE_SLOTS;
        w->tx_count -= n;
    }
    pthread_mutex_unlock(&w->tx_lock);
    return NULL;
}

/* ---- WLAN RX + 2s RSSI / 500ms MLME tick thread ---- */

static void *rx_thread_main(void *arg)
{
    struct cp_wireless *w = arg;
    /* A transfer goes after the part of a packet the last one cut off (rtl8821c_rx_cut), kept at the start. */
    uint8_t *buf = malloc(RTL8821C_RX_KEEP_MAX + RTL_USB_MAX_BULK_SZ);
    struct rx_eth_batch *batch = calloc(1, sizeof(*batch));
    size_t keep = 0;
    uint64_t last_tick = mono_ms();
    uint64_t last_rssi = last_tick;
    /* What the radio hears: probe requests say phones are in range and reception works. */
    unsigned rx_frames = 0, rx_probes = 0, rx_auth = 0, rx_bad = 0;
    uint64_t next_state = last_tick + 2000u;
    unsigned state_lines = 0;
    uint64_t ack_since = 0; /* when TCP data came in that may have an ACK not yet sent; 0: none */
    if (!buf) {
        free(batch);
        return NULL;
    }
    w->rx_batch = batch;
    wireless_raise_prio("rx");

    int wait_ms = 250;
    while (!w->stop) {
        const uint8_t *rx_src = buf;
        int got;
        if (w->wlan_usb->bulk_in_view) {
            const uint8_t *view = NULL;
            got = w->wlan_usb->bulk_in_view(w->wlan_usb, &view, RTL_USB_MAX_BULK_SZ, wait_ms);
            if (got > 0) {
                if (keep == 0) {
                    rx_src = view; /* fast path: parse straight from cached DMA view, zero copy */
                } else {
                    memcpy(buf + keep, view, (size_t)got);
                    rx_src = buf;
                }
            }
        } else {
            got = w->wlan_usb->bulk_in(w->wlan_usb, buf + keep, RTL_USB_MAX_BULK_SZ, wait_ms);
        }
        uint64_t now = mono_ms();
        if (got < 0) {
            LOGW(TAG, "RTL8821CU WLAN bulk IN ended (unplugged?)");
            w->rx_ended = 1; /* nothing more comes from the phone: the session ends (cp_wireless_dongle_gone) */
            break;
        }
        size_t len = keep + (size_t)(got > 0 ? got : 0), off = 0;
        /* Hold rtl_lock once across the transfer's packets and ap_mlme_poll; decoded Ethernet frames accumulate in
         * rx_batch and are handed to lwIP in one cp_net_eth_rx_batch() call after releasing rtl_lock. */
        pthread_mutex_lock(&w->rtl_lock);
        if (got > 0) {
            while (off + RTL8821C_RX_DESC_SZ <= len) {
                struct rtl8821c_rx_info info;
                size_t poff = 0, noff = 0;
                if (rtl8821c_parse_rx_desc(rx_src + off, len - off, &info, &poff, &noff) != 0)
                    break;
                if (info.is_c2h) /* TX reports of frames sent to the phone, among others */
                    rtl8821c_handle_c2h(&w->rtl, rx_src + off + poff, info.pkt_len);
                if (!info.is_c2h) {
                    uint8_t fc = rx_src[off + poff];
                    rx_frames++;
                    rx_bad += info.crc32_err ? 1u : 0u;
                    rx_probes += (!info.crc32_err && fc == 0x40u) ? 1u : 0u;
                    rx_auth += (!info.crc32_err && fc == 0xb0u) ? 1u : 0u;
                }
                if (!info.is_c2h && !info.crc32_err)
                    ap_mlme_rx_80211(&w->mlme, rx_src + off + poff, info.pkt_len, &info, now);
                if (noff == 0)
                    break;
                off += noff;
            }
        }
        /* Reorder holes timed out, the TIM bit off: and how long the next bulk IN may wait before that is due. */
        int due = ap_mlme_poll(&w->mlme, now);
        pthread_mutex_unlock(&w->rtl_lock);
        if (got > 0) {
            keep = rtl8821c_rx_cut(rx_src, len, off, (size_t)got == RTL_USB_MAX_BULK_SZ);
            if (keep)
                memmove(buf, rx_src + off, keep);
        }
        rx_batch_flush(w);
        wait_ms = (due < 0 || due > 250) ? 250 : (due < 1 ? 1 : due);
        if (cp_net_eth_acks_held(w->net)) {
            if (!ack_since)
                ack_since = now;
            if (got == 0 || now - ack_since >= ACK_QUIET_MS) { /* quiet (the URB stays submitted), or held long enough */
                cp_net_eth_flush_acks(w->net);
                ack_since = 0;
            } else if (wait_ms > (int)ACK_QUIET_MS) {
                wait_ms = (int)ACK_QUIET_MS;
            }
        }
        snd_check_stuck(w, now);
        if (now >= next_state) { /* 2 s after the start, every 10 s for two minutes, then once a minute */
            next_state = now + (++state_lines <= 12u ? 10000u : 60000u);
            struct ap_mlme_stats st;
            struct rtl8821c_tx_stats tx;
            struct cp_net_eth_counters nc;
            unsigned sent, dozes, unknown, bcn_up;
            int tim, assoc, authorized;
            pthread_mutex_lock(&w->rtl_lock);
            st = w->mlme.st;
            tx = w->rtl.tx_stats;
            sent = w->mlme.tx_report_n;
            dozes = w->mlme.dozes;
            unknown = w->mlme.rx_unknown;
            tim = w->mlme.tim_on;
            assoc = w->mlme.sta_assoc;
            authorized = w->mlme.sta_authorized;
            bcn_up = w->rtl.beacon_updates;
            pthread_mutex_unlock(&w->rtl_lock);
            struct snd_stats sn;
            pthread_mutex_lock(&w->snd_lock);
            sn = w->snd;
            pthread_mutex_unlock(&w->snd_lock);
            cp_net_eth_counters(w->net, &nc);
            LOGI(TAG, "radio: %u frames heard (%u with a bad CRC), %u probe requests, %u authentications, %u other stations "
                 "refused, %u told they are not associated, phone %s; it "
                 "dozed %u times, %u of its frames not understood, %u repeats dropped; to it %u unicast frames, TX "
                 "reports for %u (1 in %u): %u acked, %u failed, %u retried (%u retries), %u reports missed, last rate "
                 "0x%02x; power save: %u held, %u sent on wake, %u PS-Polls (%u answered with a frame, %u with Null), "
                 "%u dropped, TIM %s (%u set, %u cleared, %u beacon uploads, %u failed)",
                 rx_frames, rx_bad, rx_probes, rx_auth,
                 st.sta_refused, st.class3_deauth, authorized ? "connected" : assoc ? "associated" : "not here",
                 dozes, unknown, st.rx_dup, sent, st.tx_reports, AP_TX_REPORT_EVERY, tx.acked, tx.failed, tx.retried,
                 tx.retries, tx.missed, tx.last_rate, st.ps_queued, st.ps_flushed, st.ps_polls, st.ps_polled,
                 st.ps_null, st.ps_dropped, tim ? "on" : "off", st.tim_sets, st.tim_clears, bcn_up,
                 st.tim_upload_fail);
            /* cp_log lines are 1024 bytes: the rest on a second line */
            LOGI(TAG, "radio: block ack: %u accepted, %u declined, %u BAR, DELBA %u in %u out, %u frames reordered, %u "
                 "holes skipped, %u repeats dropped; TCP from the phone %lu segments (%lu past a gap, %lu sent again), "
                 "to it %lu (%lu sent again); netif %lu rx (%lu dropped), %lu tx (%lu failed); to the dongle %u "
                 "frames sent, %u failed, %u slow (%u ms or more, longest %u ms), %u dropped (queue full)",
                 st.ba_accepted, st.ba_declined, st.ba_bar, st.ba_delba_rx, st.ba_delba_tx, st.ba_held, st.ba_holes,
                 st.ba_dup, nc.rx_tcp, nc.rx_tcp_ahead, nc.rx_tcp_behind, nc.tx_tcp, nc.tx_tcp_again, nc.rx_frames,
                 nc.rx_dropped, nc.tx_frames, nc.tx_failed, sn.sent, sn.failed, sn.slow, SND_SLOW_MS, sn.max_ms,
                 sn.dropped);
            pthread_mutex_lock(&w->rtl_lock);
            rtl8821c_log_state(&w->rtl);
            pthread_mutex_unlock(&w->rtl_lock);
        }
        if (now - last_tick >= 500u) {
            last_tick = now;
            pthread_mutex_lock(&w->rtl_lock);
            ap_mlme_tick(&w->mlme, now);
            if (w->mlme.sta_assoc && now - last_rssi >= 2000u) {
                last_rssi = now;
                (void)rtl8821c_send_rssi_monitor(&w->rtl, 1u, w->mlme.last_rssi_pct);
            }
            pthread_mutex_unlock(&w->rtl_lock);
        }
    }
    w->rx_batch = NULL;
    free(batch);
    free(buf);
    return NULL;
}

static void on_bt_rfcomm_ready(void *user, struct cp_stream *stream, const char *peer_mac)
{
    struct cp_wireless *w = user;
    if (w->cfg.on_rfcomm_ready)
        w->cfg.on_rfcomm_ready(w->cfg.user, stream, peer_mac);
}

static void on_bt_rfcomm_closed(void *user, const char *peer_mac)
{
    struct cp_wireless *w = user;
    if (w->cfg.on_rfcomm_closed)
        w->cfg.on_rfcomm_closed(w->cfg.user, peer_mac);
}

/* From Bluetooth's event thread: only marked here, the key takes 0.3 s of the CPU (cp_wireless_rotate_if_paired). */
static void on_bt_paired(void *user, const char *peer_mac)
{
    struct cp_wireless *w = user;
    (void)peer_mac;
    pthread_mutex_lock(&w->psk_lock);
    w->psk_due = 1;
    pthread_mutex_unlock(&w->psk_lock);
    LOGI(TAG, "a phone paired: the Wi-Fi password is made anew before it is sent");
}

int cp_wireless_rotate_if_paired(struct cp_wireless *w)
{
    char psk[sizeof(w->passphrase)];
    uint8_t pmk[sizeof(w->pmk)];
    int due;
    if (!w)
        return 0;
    pthread_mutex_lock(&w->psk_lock);
    due = w->psk_due;
    w->psk_due = 0;
    pthread_mutex_unlock(&w->psk_lock);
    if (!due)
        return 0;
    pthread_mutex_lock(&w->rtl_lock); /* the random generator is also the RX thread's (cb_rand) */
    int rc = make_psk(w, psk);
    pthread_mutex_unlock(&w->rtl_lock);
    if (rc != 0 || ap_wpa2_pbkdf2_pmk(psk, w->ssid, pmk) != 0) {
        LOGW(TAG, "new Wi-Fi password: %s failed, the old password stays until the next try",
             rc != 0 ? "the random generator" : "making its WPA2 key");
        memset(psk, 0, sizeof(psk));
        pthread_mutex_lock(&w->psk_lock);
        w->psk_due = 1; /* tried again before the next 0x5703 */
        pthread_mutex_unlock(&w->psk_lock);
        return -1;
    }
    pthread_mutex_lock(&w->rtl_lock);
    ap_mlme_set_pmk(&w->mlme, pmk);
    pthread_mutex_unlock(&w->rtl_lock);
    memcpy(w->passphrase, psk, sizeof(w->passphrase));
    memcpy(w->pmk, pmk, sizeof(w->pmk));
    save_psk(w->cfg.state_dir, w->passphrase);
    memset(psk, 0, sizeof(psk));
    memset(pmk, 0, sizeof(pmk));
    LOGI(TAG, "new Wi-Fi password made for the phone that paired");
    return 1;
}

/* The random generator's seed (timer jitter, ~0.25 s on the CIC), the passphrase and the WPA2 key made of it (PBKDF2,
 * 0.3 s of the CPU): none needs the radio. */
static void *keys_main(void *arg)
{
    struct cp_wireless *w = arg;
    /* Seed the CTR_DRBG from the entropy source. On the CIC entropy comes from
     * timer jitter and can be briefly unavailable, so retry a few times with a
     * short wait before giving up, rather than ever falling back to a weak
     * source. Needed at every start, a stored password or not: the GTK and
     * the ANonces come from it too. */
    for (int attempt = 0; attempt < 5 && !w->rng_ready; attempt++) {
        if (mbedtls_ctr_drbg_seed(&w->drbg, mbedtls_entropy_func, &w->entropy,
                                  (const unsigned char *)"bmw-cic-wifi", 12) == 0) {
            w->rng_ready = 1;
            break;
        }
        {
            struct timespec ts = {0, 200000000}; /* 0.2 s */
            nanosleep(&ts, NULL);
        }
    }
    w->keys_ok = load_or_make_psk(w, w->cfg.state_dir) == 0 &&
                 ap_wpa2_pbkdf2_pmk(w->passphrase, w->ssid, w->pmk) == 0;
    return NULL;
}

static const char *fw_dir_of(const struct cp_wireless *w)
{
    return w->cfg.fw_dir ? w->cfg.fw_dir : "/mnt/hbdebug/cpl/fw";
}

/* Bluetooth's firmware and controller setup. It stays closed: no phone can connect until bt_stack_open(). */
static void *bt_start_main(void *arg)
{
    struct cp_wireless *w = arg;
    struct bt_stack_cfg bcfg;
    memset(&bcfg, 0, sizeof(bcfg));
    bcfg.local_name = w->ssid;
    bcfg.fw_dir = fw_dir_of(w);
    bcfg.state_dir = w->cfg.state_dir;
    bcfg.on_rfcomm_ready = on_bt_rfcomm_ready;
    bcfg.on_rfcomm_closed = on_bt_rfcomm_closed;
    bcfg.on_paired = on_bt_paired;
    bcfg.user = w;
    bcfg.closed = 1;
    w->bt = bt_stack_start(w->bt_usb, &bcfg);
    return NULL;
}

/* Starts fn as a helper, or runs it here if no thread can be made. */
static void helper_start(struct cp_wireless *w, pthread_t *t, int *running, void *(*fn)(void *))
{
    *running = pthread_create(t, NULL, fn, w) == 0;
    if (!*running)
        (void)fn(w);
}

/* Waits for a helper. */
static void helper_join(pthread_t t, int *running)
{
    if (*running)
        pthread_join(t, NULL);
    *running = 0;
}

static int start_cancelled(const struct cp_wireless *w) { return w->cfg.cancelled && w->cfg.cancelled(); }

static const char *g_failed = ""; /* the step the last cp_wireless_start failed at */

const char *cp_wireless_failed_step(void) { return g_failed; }

struct cp_wireless *cp_wireless_start(struct rtl_usb *wlan_usb, struct bt_hci_usb *bt_usb,
                                      const struct cp_wireless_cfg *cfg)
{
    struct cp_wireless *w;
    g_failed = "start";
    if (!wlan_usb || !cfg)
        return NULL;
    w = calloc(1, sizeof(*w));
    if (!w)
        return NULL;
    w->cfg = *cfg;
    w->wlan_usb = wlan_usb;
    w->bt_usb = bt_usb;
    w->channel = cfg->channel ? cfg->channel : 36u;
    w->bw_mhz = cfg->bw_mhz ? cfg->bw_mhz : 40u;
    snprintf(w->ssid, sizeof(w->ssid), "%s", (cfg->name && cfg->name[0]) ? cfg->name : "BMW CIC");
    pthread_mutex_init(&w->rtl_lock, NULL);
    pthread_mutex_init(&w->tx_lock, NULL);
    pthread_cond_init(&w->tx_cond, NULL);
    pthread_mutex_init(&w->snd_lock, NULL);
    pthread_cond_init(&w->snd_cond, NULL);
    pthread_mutex_init(&w->psk_lock, NULL);

    mbedtls_entropy_init(&w->entropy);
    mbedtls_ctr_drbg_init(&w->drbg);
    helper_start(w, &w->keys_thread, &w->keys_running, keys_main);

    /* 1. Initialize RTL8821CU WLAN hardware & firmware. Bluetooth's firmware loads beside the second half: the chip's
     * power sequence and EFUSE, which both sides share, are done then. The phone is let in, and called, only once the
     * access point is up: it looks for it as soon as it is connected. */
    char efuse_file[300];
    if (cfg->state_dir && cfg->state_dir[0])
        snprintf(efuse_file, sizeof(efuse_file), "%s/wifi_efuse.bin", cfg->state_dir);
    else
        efuse_file[0] = '\0';
    int rc = rtl8821c_boot_dir(&w->rtl, wlan_usb, fw_dir_of(w), efuse_file[0] ? efuse_file : NULL);
    if (rc == 0 && start_cancelled(w))
        goto cancelled;
    if (rc == 0) {
        if (bt_usb)
            helper_start(w, &w->bt_thread, &w->bt_starting, bt_start_main);
        rc = rtl8821c_radio_init(&w->rtl);
    }
    if (rc != 0) {
        g_failed = w->rtl.failed ? w->rtl.failed : "Wi-Fi init";
        LOGE(TAG, "RTL8821CU WLAN init failed: %s", g_failed);
        goto fail;
    }
    if (start_cancelled(w))
        goto cancelled;
    memcpy(w->bssid, w->rtl.efuse.mac, 6);
    if ((w->bssid[0] | w->bssid[1] | w->bssid[2] | w->bssid[3] | w->bssid[4] | w->bssid[5]) == 0 ||
        (w->bssid[0] & 1u)) {
        static const uint8_t fb[6] = {0x02, 0x43, 0x49, 0x43, 0x88, 0x21};
        memcpy(w->bssid, fb, 6);
    }

    /* 2. Start 5 GHz WPA2-PSK SoftAP + autonomous beacon. */
    g_failed = "Wi-Fi access point";
    if (rtl8821c_start_ap(&w->rtl, w->bssid, w->channel, w->bw_mhz) != 0)
        goto fail;
    helper_join(w->keys_thread, &w->keys_running);
    if (!w->keys_ok)
        goto fail;
    if (start_cancelled(w))
        goto cancelled;

    struct ap_mlme_cfg mcfg;
    memset(&mcfg, 0, sizeof(mcfg));
    memcpy(mcfg.bssid, w->bssid, 6);
    snprintf(mcfg.ssid, sizeof(mcfg.ssid), "%s", w->ssid);
    memcpy(mcfg.pmk, w->pmk, sizeof(mcfg.pmk));
    if (rng_fill(w, mcfg.gtk, sizeof(mcfg.gtk)) != 0)
        goto fail;
    mcfg.channel = w->channel;
    mcfg.bw_mhz = w->bw_mhz;
    mcfg.sta_idle_timeout_ms = 15000;

    struct ap_mlme_ops mops;
    memset(&mops, 0, sizeof(mops));
    mops.tx_80211 = cb_tx_80211;
    mops.cam_set_key = cb_cam_set;
    mops.cam_clear_key = cb_cam_clr;
    mops.sta_ra_init = cb_sta_ra;
    mops.sta_media_status = cb_sta_media;
    mops.rx_eth = cb_rx_eth;
    mops.rx_eth_buf = cb_rx_eth_buf;
    mops.rand_bytes = cb_rand;
    mops.on_sta_authorized = cb_sta_authorized;
    mops.on_sta_disconnected = cb_sta_disconnected;
    mops.beacon_changed = cb_beacon_changed;
    mops.user = w;
    ap_mlme_init(&w->mlme, &mcfg, &mops);

    g_failed = "Wi-Fi beacon";
    uint8_t bcn[320];
    uint8_t tim_off = 0;
    size_t blen = ap_mlme_build_beacon(&w->mlme, bcn, sizeof(bcn), &tim_off);
    if (blen == 0 || rtl8821c_set_beacon(&w->rtl, bcn, blen, tim_off) != 0)
        goto fail;

    /* 3. Start TX writer thread + dual-stack lwIP netif (192.168.50.1/24 + fe80::). */
    g_failed = "network";
    w->sndq = calloc(SND_SLOTS, sizeof(*w->sndq));
    if (!w->sndq || pthread_create(&w->snd_thread, NULL, snd_thread_main, w) != 0)
        goto fail;
    w->snd_running = 1;
    w->txq = calloc(TX_QUEUE_SLOTS, sizeof(*w->txq));
    if (!w->txq || pthread_create(&w->tx_thread, NULL, tx_thread_main, w) != 0)
        goto fail;
    w->tx_running = 1;

    struct cp_net_eth_cfg ncfg;
    memset(&ncfg, 0, sizeof(ncfg));
    memcpy(ncfg.mac, w->bssid, 6);
    ncfg.ipv4[0] = 192;
    ncfg.ipv4[1] = 168;
    ncfg.ipv4[2] = 50;
    ncfg.ipv4[3] = 1;
    ncfg.netmask[0] = 255;
    ncfg.netmask[1] = 255;
    ncfg.netmask[2] = 255;
    ncfg.netmask[3] = 0;
    ncfg.mtu = 1500;
    ncfg.tx = net_tx_cb;
    ncfg.tx_user = w;
    w->net = cp_net_eth_start(&ncfg);
    if (!w->net)
        goto fail;

    /* 4. Start DHCPv4 server & mDNS responder. */
    struct cp_dhcpd_cfg dcfg = {
        .server_ip = {192, 168, 50, 1},
        .client_ip = {192, 168, 50, 2},
        .netmask = {255, 255, 255, 0},
        .lease_sec = 86400,
    };
    w->dhcpd = cp_dhcpd_start(cp_net_eth_netif(w->net), &dcfg);

    struct cp_mdns_cfg mdcfg;
    memset(&mdcfg, 0, sizeof(mdcfg));
    snprintf(mdcfg.instance_name, sizeof(mdcfg.instance_name), "%s", w->ssid);
    mdcfg.port = (uint16_t)(cfg->airplay_port ? cfg->airplay_port : 7000);
    memcpy(mdcfg.ipv4, ncfg.ipv4, 4);
    mdcfg.has_ipv4 = 1;
    cp_net_eth_ipv6(w->net, mdcfg.ipv6);
    mdcfg.has_ipv6 = 1;
    if (cfg->device_id)
        snprintf(mdcfg.deviceid, sizeof(mdcfg.deviceid), "%s", cfg->device_id);
    mdcfg.features = cfg->features;
    mdcfg.flags = 0x04;
    snprintf(mdcfg.model, sizeof(mdcfg.model), "CIC HIGH");
    if (cfg->source_version)
        snprintf(mdcfg.srcvers, sizeof(mdcfg.srcvers), "%s", cfg->source_version);
    if (cfg->pairing_id)
        snprintf(mdcfg.pi, sizeof(mdcfg.pi), "%s", cfg->pairing_id);
    if (cfg->public_key_hex)
        snprintf(mdcfg.pk, sizeof(mdcfg.pk), "%s", cfg->public_key_hex);
    mdcfg.on_ctrl = cb_ctrl_found;
    mdcfg.user = w;
    for (int i = 0; i < cfg->mdns_extra_count && i < CP_MDNS_EXTRA_MAX; i++)
        mdcfg.extra[mdcfg.extra_count++] = cfg->mdns_extra[i];
    w->mdns = cp_mdns_start(cp_net_eth_netif(w->net), &mdcfg);

    struct cp_ctrl_cfg ccfg;
    memset(&ccfg, 0, sizeof(ccfg));
    ccfg.device_id = cfg->device_id;
    ccfg.source_version = cfg->source_version;
    ccfg.browse = cb_ctrl_browse;
    ccfg.has_address = cb_has_address;
    ccfg.came = cb_came;
    ccfg.on_progress = cb_progress;
    ccfg.unpublished = cb_ctrl_unpublished;
    ccfg.user = w;
    w->ctrl = cp_ctrl_start(&ccfg);
    if (!w->dhcpd || !w->mdns || !w->ctrl) /* the phone could join and nothing more */
        goto fail;

    /* 5. Start WLAN RX thread. */
    if (pthread_create(&w->rx_thread, NULL, rx_thread_main, w) != 0)
        goto fail;
    w->rx_running = 1;

    /* 6. The access point answers: Bluetooth (optional if bt_usb != NULL) may let phones in. */
    if (bt_usb) {
        g_failed = "Bluetooth";
        helper_join(w->bt_thread, &w->bt_starting);
        if (!w->bt) {
            LOGE(TAG, "RTL8821CU Bluetooth init failed");
            goto fail;
        }
        if (start_cancelled(w))
            goto cancelled;
        bt_stack_open(w->bt);
    }
    LOGI(TAG, "Wireless CarPlay transport up: SSID='%s' ch=%u (%u MHz) IP=%s BT=%s", w->ssid,
         (unsigned)w->channel, (unsigned)w->bw_mhz, cp_net_eth_ipv4_text(w->net),
         w->bt ? "on" : "none");
    g_failed = "";
    return w;

cancelled:
    g_failed = "cancelled";
    LOGI(TAG, "wireless start cancelled");
    cp_wireless_stop(w);
    return NULL;
fail:
    LOGE(TAG, "wireless start failed at: %s", g_failed);
    cp_wireless_stop(w);
    return NULL;
}

void cp_wireless_stop(struct cp_wireless *w)
{
    if (!w)
        return;
    w->stop = 1;
    (void)helper_join(w->keys_thread, &w->keys_running);
    (void)helper_join(w->bt_thread, &w->bt_starting);
    if (w->bt) {
        bt_stack_stop(w->bt);
        w->bt = NULL;
    }
    if (w->rx_running) {
        pthread_join(w->rx_thread, NULL);
        w->rx_running = 0;
    }
    /* After the RX thread, which is what calls cp_ctrl_joined, _left and _found. */
    cp_ctrl_stop(w->ctrl);
    w->ctrl = NULL;
    if (w->mdns) {
        cp_mdns_stop(w->mdns);
        w->mdns = NULL;
    }
    if (w->dhcpd) {
        cp_dhcpd_stop(w->dhcpd);
        w->dhcpd = NULL;
    }
    if (w->net) {
        cp_net_eth_stop(w->net);
        w->net = NULL;
    }
    if (w->tx_running) {
        pthread_mutex_lock(&w->tx_lock);
        w->tx_stop = 1;
        pthread_cond_broadcast(&w->tx_cond);
        pthread_mutex_unlock(&w->tx_lock);
        pthread_join(w->tx_thread, NULL);
        w->tx_running = 0;
    }
    free(w->txq);
    w->txq = NULL;
    if (w->snd_running) { /* after every thread that queues frames */
        pthread_mutex_lock(&w->snd_lock);
        w->snd_stop = 1;
        pthread_cond_broadcast(&w->snd_cond);
        pthread_mutex_unlock(&w->snd_lock);
        pthread_join(w->snd_thread, NULL);
        w->snd_running = 0;
        LOGI(TAG, "to the dongle: %u frames sent, %u failed, %u slow (%u ms or more, longest %u ms), %u dropped",
             w->snd.sent, w->snd.failed, w->snd.slow, SND_SLOW_MS, w->snd.max_ms, w->snd.dropped);
    }
    free(w->sndq);
    w->sndq = NULL;
    if (w->rtl.usb) { /* also after a failed start: the chip is powered off for the next one */
        if (w->rtl.ap_running)
            ap_mlme_deauth_sta(&w->mlme, 3u);
        rtl8821c_deinit(&w->rtl);
    }
    ap_mlme_free(&w->mlme); /* zeroed by calloc if the start failed before ap_mlme_init */
    mbedtls_ctr_drbg_free(&w->drbg);
    mbedtls_entropy_free(&w->entropy);
    pthread_cond_destroy(&w->tx_cond);
    pthread_mutex_destroy(&w->tx_lock);
    pthread_cond_destroy(&w->snd_cond);
    pthread_mutex_destroy(&w->snd_lock);
    pthread_mutex_destroy(&w->rtl_lock);
    pthread_mutex_destroy(&w->psk_lock);
    memset(w->passphrase, 0, sizeof(w->passphrase));
    memset(w->pmk, 0, sizeof(w->pmk));
    free(w);
}

const char *cp_wireless_ssid(const struct cp_wireless *w) { return w ? w->ssid : ""; }
const char *cp_wireless_passphrase(const struct cp_wireless *w) { return w ? w->passphrase : ""; }
const uint8_t *cp_wireless_bssid(const struct cp_wireless *w) { return w ? w->bssid : NULL; }
const char *cp_wireless_bt_mac(const struct cp_wireless *w)
{
    return (w && w->bt) ? bt_stack_mac(w->bt) : "";
}
const char *cp_wireless_ipv4(const struct cp_wireless *w)
{
    return (w && w->net) ? cp_net_eth_ipv4_text(w->net) : "";
}
const char *cp_wireless_ipv6(const struct cp_wireless *w)
{
    return (w && w->net) ? cp_net_eth_ipv6_text(w->net) : "";
}
int cp_wireless_channel(const struct cp_wireless *w) { return w ? (int)w->channel : 36; }
int cp_wireless_dongle_gone(const struct cp_wireless *w) { return w ? w->rx_ended : 0; }

int cp_wireless_page_phone(struct cp_wireless *w, int force)
{
    return (w && w->bt) ? bt_stack_page_bonded(w->bt, force) : -1;
}

int cp_wireless_recall(struct cp_wireless *w, const char *peer_mac, int force)
{
    return (w && w->bt) ? bt_stack_recall(w->bt, peer_mac, force) : -1;
}

void cp_wireless_recall_hold(struct cp_wireless *w, int off)
{
    if (w && w->bt)
        bt_stack_recall_hold(w->bt, off);
}

void cp_wireless_drop_bt(struct cp_wireless *w)
{
    if (w && w->bt)
        bt_stack_drop_link(w->bt);
}

void cp_wireless_mark_manual_disconnect(struct cp_wireless *w, const char *peer_mac)
{
    if (w && w->bt && peer_mac && peer_mac[0])
        bt_stack_mark_manual_disconnect(w->bt, peer_mac);
}

void cp_wireless_clear_manual_disconnect(struct cp_wireless *w)
{
    if (w && w->bt)
        bt_stack_clear_manual_disconnect(w->bt);
}

void cp_wireless_phones(struct cp_wireless *w, const char *session_peer)
{
    uint8_t out[AP_SHUT_OUT_MAX][6];
    int n;
    if (!w || !w->bt)
        return;
    bt_stack_hold(w->bt, session_peer);
    n = bt_stack_shut_out(w->bt, session_peer, out, AP_SHUT_OUT_MAX);
    if (n == w->shut_out_n && memcmp(out, w->shut_out, (size_t)n * 6u) == 0)
        return;
    memcpy(w->shut_out, out, (size_t)n * 6u);
    w->shut_out_n = n;
    pthread_mutex_lock(&w->rtl_lock);
    ap_mlme_shut_out(&w->mlme, out, n);
    pthread_mutex_unlock(&w->rtl_lock);
}

void cp_wireless_phone_used(struct cp_wireless *w, const char *peer_mac, const uint8_t *sta)
{
    if (!w || !w->bt)
        return;
    bt_stack_mark_used(w->bt, peer_mac);
    if (sta)
        bt_stack_learn_wifi(w->bt, peer_mac, sta);
}

int cp_wireless_phone_by_wifi(struct cp_wireless *w, const uint8_t sta[6], char out[18])
{
    out[0] = '\0';
    return w && w->bt ? bt_stack_peer_by_wifi(w->bt, sta, out) : 0;
}
